#!/usr/bin/env bash
set -euo pipefail

# ============================================================
# stress_preambles.sh (v2)
#
# Goal: quickly and repeatably identify the best preamble + payload length
# using your *current* tx_test (CRC16+SEQ, --repeat/--gap_ms) and
# your *updated* rx_view (emits [PKT] ok=... seq=... and score ... lines).
#
# Outputs:
#   - $OUT_DIR/summary.csv            (row per test)
#   - $OUT_DIR/best_by_preamble.csv   (best len for each preamble)
#   - $OUT_DIR/best_overall.csv       (top results overall)
#   - $OUT_DIR/run_report.txt         (human-readable rollup)
#
# Notes:
# - We treat "unique_ok" (unique SEQ values decoded) as the key success metric.
# - We also track dup_ok, bad, PER, and a simple score for ranking.
# - We keep RX alive only for the test window; TX runs burst mode and exits.
# ============================================================

RX_BIN="${RX_BIN:-./build/rx_view}"
TX_BIN="${TX_BIN:-./build/tx_test}"

# --- knobs you may tweak ---
declare -a RX_ARGS_BASE=(--liquid)   # add --print if you want ASCII (big logs)
declare -a TX_ARGS_BASE=()

RUN_RX_SECONDS="${RUN_RX_SECONDS:-7}"      # RX runtime per test
STARTUP_DELAY="${STARTUP_DELAY:-0.6}"      # delay between starting RX and starting TX
COOLDOWN="${COOLDOWN:-0.4}"                # delay between tests

TX_REPEAT="${TX_REPEAT:-25}"               # packets per test
TX_GAP_MS="${TX_GAP_MS:-20}"               # silence gap between packets (ms)
TX_DEV_INDEX="${TX_DEV_INDEX:-1}"          # TX device index (matches your tx_test default)
# RX_DEV_INDEX currently not configurable in rx_view (it opens index 0 internally)
# ---------------------------

# Pick timeout binary (mac-safe)
TIMEOUT_BIN=""
if command -v gtimeout >/dev/null 2>&1; then
  TIMEOUT_BIN="gtimeout"
elif command -v timeout >/dev/null 2>&1; then
  TIMEOUT_BIN="timeout"
else
  echo "Error: need timeout. Install coreutils (brew install coreutils) for gtimeout." >&2
  exit 1
fi

# stdbuf may not exist on macOS; degrade gracefully
STDBUF=()
if command -v stdbuf >/dev/null 2>&1; then
  STDBUF=(stdbuf -oL -eL)
fi

# Output locations
: "${OUT_DIR:=./stress_logs}"
mkdir -p "$OUT_DIR"
: "${CSV:=$OUT_DIR/summary.csv}"
BEST_BY_PREAMBLE="$OUT_DIR/best_by_preamble.csv"
BEST_OVERALL="$OUT_DIR/best_overall.csv"
REPORT_TXT="$OUT_DIR/run_report.txt"

# Preambles to test
PREAMBLES=(
  "custom"
  "barker13"
  "pn63"
  "pn127"
  "bytes:a55aa55aa55aa55a"
)

# Payload lengths (bytes)
LENS=(8 16 32 64 96 128 192 256 320 384 448 504 512)

BASE_TEXT='Lorem ipsum dolor sit amet consectetur adipiscing elit. Pretium tellus duis convallis tempus leo eu aenean. Iaculis massa nisl malesuada lacinia integer nunc posuere. Conubia nostra inceptos himenaeos orci varius natoque penatibus. Nulla molestie mattis scelerisque maximus eget fermentum odio. Blandit quis suspendisse aliquet nisi sodales consequat magna. Ligula congue sollicitudin erat viverra ac tincidunt nam. Velit aliquam imperdiet mollis nullam volutpat porttitor ullamcorper. Dui felis venenatis ultrices proin libero feugiat tristique. Cubilia curae hac habitasse platea dictumst lorem ipsum. Sem placerat in id cursus mi pretium tellus. Fringilla lacus nec metus bibendum egestas iaculis massa. Taciti sociosqu ad litora torquent per conubia nostra. Ridiculus mus donec rhoncus eros lobortis nulla molestie. Mauris pharetra vestibulum fusce dictum risus blandit quis. Finibus facilisis dapibus etiam interdum tortor ligula congue. Justo lectus commodo augue arcu dignissim velit aliquam. Primis vulputate ornare sagittis vehicula praesent dui felis. Senectus netus suscipit auctor curabitur facilisi cubilia curae. Quisque faucibus ex sapien vitae pellentesque sem placerat.'

ts_now() { date +"%Y-%m-%d %H:%M:%S"; }

make_msg() {
  local n="$1"
  if (( n < 2 )); then
    echo ""
    return
  fi
  local target=$((n-1))
  local s="$BASE_TEXT"
  while ((${#s} < target)); do s="$s $BASE_TEXT"; done
  echo "${s:0:target}"$'\n'
}

# Safe array expansion even under set -u
arr() { local name="$1"; shift; eval 'printf "%s\0" "${'"$name"'[@]:-}"'; }

# ------------------------------------------------------------
# Parsers
# ------------------------------------------------------------

# Parse RX packet events from rx_log.
# Expects rx_view to emit:
#   [PKT] ok=1 ... seq=123 ...
#   [PKT] ok=0 ... (optional; your updated rx_view prints ok=0 too, throttled)
# Also expects periodic/final:
#   score ... unique_ok=... dupe_ok=... bad=... crc_fail=... pkt_emitted=...
#
# Outputs: ok_unique ok_dupe bad have_pkt_lines have_score_line
parse_rx_metrics() {
  local rx_log="$1"

  local ok_unique=0 ok_dupe=0 bad=0
  local have_pkt=0 have_score=0

  if grep -q '^\[PKT\]' "$rx_log" 2>/dev/null; then
    have_pkt=1
    read -r ok_unique ok_dupe bad < <(awk '
      $1=="[PKT]"{
        ok=""; seq="";
        for(i=2;i<=NF;i++){
          if($i ~ /^ok=/)  {split($i,a,"="); ok=a[2]}
          if($i ~ /^seq=/) {split($i,a,"="); seq=a[2]}
        }
        if(ok=="1" && seq!=""){
          if(seen[seq]++==0) uniq++;
          else dup++;
        }
        if(ok=="0") bad++;
      }
      END{ print (uniq+0), (dup+0), (bad+0) }
    ' "$rx_log")
  fi

  # If score line exists, prefer its unique_ok/dupe_ok/bad because it's already de-duped.
  # We take the *last* score line in the log (final summary).
  if grep -q '^score ' "$rx_log" 2>/dev/null; then
    have_score=1
    # shellcheck disable=SC2016
    read -r ok_u_s ok_d_s bad_s < <(awk '
      $1=="score"{
        u=d=b="";
        for(i=2;i<=NF;i++){
          if($i ~ /^unique_ok=/){split($i,a,"="); u=a[2]}
          if($i ~ /^dupe_ok=/){split($i,a,"="); d=a[2]}
          if($i ~ /^bad=/){split($i,a,"="); b=a[2]}
        }
        if(u!=""){U=u}
        if(d!=""){D=d}
        if(b!=""){B=b}
      }
      END{
        print (U+0), (D+0), (B+0)
      }' "$rx_log")
    # If score line seems sane (>= pkt parsing), use it.
    # (Also helps if [PKT] lines were throttled.)
    ok_unique="$ok_u_s"
    ok_dupe="$ok_d_s"
    bad="$bad_s"
  fi

  echo "$ok_unique" "$ok_dupe" "$bad" "$have_pkt" "$have_score"
}

# Parse TX sent_packets from tx_log (tx_test prints: sent_packets=N)
parse_tx_sent() {
  local tx_log="$1"
  local sent=0
  if grep -q 'sent_packets=' "$tx_log" 2>/dev/null; then
    sent="$(grep -o 'sent_packets=[0-9]\+' "$tx_log" | tail -n1 | cut -d= -f2)"
  fi
  echo "$sent"
}

# ------------------------------------------------------------
# CSV / Reporting setup
# ------------------------------------------------------------

# CSV header
echo "timestamp,preamble,len_bytes,tx_repeat,tx_gap_ms,tx_sent,rx_ok_unique,rx_ok_dupe,rx_bad,per,score,rx_cmd,tx_cmd,notes,rx_log,tx_log" > "$CSV"

# Write report header
{
  echo "stress_preambles.sh v2"
  echo "Timestamp: $(ts_now)"
  echo "RX_BIN: $RX_BIN"
  echo "TX_BIN: $TX_BIN"
  echo "RUN_RX_SECONDS=$RUN_RX_SECONDS STARTUP_DELAY=$STARTUP_DELAY COOLDOWN=$COOLDOWN"
  echo "TX_REPEAT=$TX_REPEAT TX_GAP_MS=$TX_GAP_MS TX_DEV_INDEX=$TX_DEV_INDEX"
  echo
} > "$REPORT_TXT"

# ------------------------------------------------------------
# One test
# ------------------------------------------------------------

run_one() {
  local preamble="$1"
  local len="$2"

  local msg
  msg="$(make_msg "$len")"

  local safe_preamble="${preamble//[^a-zA-Z0-9:._-]/_}"
  local rx_log="$OUT_DIR/rx_${safe_preamble}_len${len}.log"
  local tx_log="$OUT_DIR/tx_${safe_preamble}_len${len}.log"

  local notes=""

  # Build RX command
  local rx_cmd=( "$RX_BIN" )
  while IFS= read -r -d '' x; do rx_cmd+=( "$x" ); done < <(arr RX_ARGS_BASE)
  rx_cmd+=( "--preamble=$preamble" )

  # Build TX command (burst mode)
  local tx_cmd=( "$TX_BIN" "$msg" )
  while IFS= read -r -d '' x; do tx_cmd+=( "$x" ); done < <(arr TX_ARGS_BASE)
  tx_cmd+=(
    "--preamble=$preamble"
    "--lenbytes=$len"
    "--repeat=$TX_REPEAT"
    "--gap_ms=$TX_GAP_MS"
    "--dev_index=$TX_DEV_INDEX"
  )

  # Start RX window
  ( "$TIMEOUT_BIN" "$RUN_RX_SECONDS" "${STDBUF[@]}" "${rx_cmd[@]}" ) >"$rx_log" 2>&1 &
  local rx_pid=$!

  sleep "$STARTUP_DELAY"

  # Run TX (should exit on its own)
  if ! "${STDBUF[@]}" "${tx_cmd[@]}" >"$tx_log" 2>&1; then
    notes="TX exited nonzero"
  fi

  # Wait for RX to finish
  wait "$rx_pid" >/dev/null 2>&1 || true

  # Parse RX
  local rx_ok_unique rx_ok_dupe rx_bad have_pkt have_score
  read -r rx_ok_unique rx_ok_dupe rx_bad have_pkt have_score < <(parse_rx_metrics "$rx_log")

  if (( have_score == 0 )); then
    notes="${notes:+$notes; }no_score_line_in_rx_log(check rx_view build)"
  fi
  if (( have_pkt == 0 )); then
    notes="${notes:+$notes; }no_[PKT]_lines_in_rx_log(check rx_view throttling/build)"
  fi

  # Parse TX sent
  local tx_sent
  tx_sent="$(parse_tx_sent "$tx_log")"
  if (( tx_sent == 0 )); then
    tx_sent="$TX_REPEAT"
    notes="${notes:+$notes; }tx_sent_missing(assuming TX_REPEAT)"
  fi

  # PER = 1 - ok_unique/tx_sent
  local per="NA"
  if (( tx_sent > 0 )); then
    per="$(awk -v ok="$rx_ok_unique" -v tx="$tx_sent" 'BEGIN{printf "%.4f", 1.0 - (ok/tx)}')"
  fi

  # Score for ranking:
  # - reward unique deliveries strongly
  # - penalize bad CRC and dupes
  # Score = unique_ok - 0.50*dupe_ok - 1.25*bad
  local score
  score="$(awk -v u="$rx_ok_unique" -v d="$rx_ok_dupe" -v b="$rx_bad" 'BEGIN{printf "%.3f", u - 0.50*d - 1.25*b}')"

  # Command strings
  local rx_str tx_str
  rx_str="$(printf "%q " "${rx_cmd[@]}")"
  tx_str="$(printf "%q " "${tx_cmd[@]}")"

  # Append CSV row
  echo "$(ts_now),$preamble,$len,$TX_REPEAT,$TX_GAP_MS,$tx_sent,$rx_ok_unique,$rx_ok_dupe,$rx_bad,$per,$score,\"$rx_str\",\"$tx_str\",\"$notes\",\"$rx_log\",\"$tx_log\"" >> "$CSV"

  # Print one-line progress
  printf "%-19s  %-14s  len=%-4s  tx=%-3s  ok=%-3s  dup=%-3s  bad=%-3s  PER=%-6s  score=%-7s  %s\n" \
    "$(ts_now)" "$preamble" "$len" "$tx_sent" "$rx_ok_unique" "$rx_ok_dupe" "$rx_bad" "$per" "$score" "$notes"

  sleep "$COOLDOWN"
}

# ------------------------------------------------------------
# Post-processing
# ------------------------------------------------------------

postprocess() {
  # best_by_preamble.csv: for each preamble, choose row with:
  #   max rx_ok_unique, then min rx_bad, then min PER, then max score
  awk -F',' '
    NR==1 { next }
    {
      pre=$2
      ok=$7+0
      dupe=$8+0
      bad=$9+0
      per=$10
      score=$11+0
      # Key tuple:
      #   ok desc, bad asc, per asc (NA treated as 999), score desc
      perv = (per=="NA" ? 999.0 : per+0.0)

      # store best row string and best tuple
      if(!(pre in best_ok) ||
         ok > best_ok[pre] ||
         (ok==best_ok[pre] && bad < best_bad[pre]) ||
         (ok==best_ok[pre] && bad==best_bad[pre] && perv < best_per[pre]) ||
         (ok==best_ok[pre] && bad==best_bad[pre] && perv==best_per[pre] && score > best_score[pre])
      ){
        best_ok[pre]=ok
        best_bad[pre]=bad
        best_per[pre]=perv
        best_score[pre]=score
        best_row[pre]=$0
      }
    }
    END{
      print "preamble,len_bytes,tx_sent,rx_ok_unique,rx_ok_dupe,rx_bad,per,score,rx_log,tx_log"
      for(pre in best_row){
        split(best_row[pre],a,",")
        # columns in summary.csv:
        # 1 ts,2 pre,3 len,4 tx_repeat,5 gap,6 tx_sent,7 ok,8 dupe,9 bad,10 per,11 score,12 rx_cmd,13 tx_cmd,14 notes,15 rx_log,16 tx_log
        printf "%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\n", a[2],a[3],a[6],a[7],a[8],a[9],a[10],a[11],a[15],a[16]
      }
    }
  ' "$CSV" | sort -t',' -k1,1 > "$BEST_BY_PREAMBLE"

  # best_overall.csv: top 15 rows overall by:
  #   max ok_unique, min bad, min PER, max score
  {
    head -n1 "$CSV"
    tail -n +2 "$CSV" \
      | awk -F',' '
        {
          ok=$7+0; bad=$9+0; per=$10; score=$11+0
          perv=(per=="NA"?999.0:per+0.0)
          # print a sortable key + original
          printf "%06d,%06d,%09.6f,%012.6f,%s\n", (999999-ok), bad, perv, (-score), $0
        }' \
      | sort -t',' -k1,1 -k2,2 -k3,3 -k4,4 \
      | head -n 15 \
      | cut -d',' -f5-
  } > "$BEST_OVERALL"

  # Human report
  {
    echo
    echo "===== BEST OVERALL (top 15) ====="
    column -s, -t < "$BEST_OVERALL" 2>/dev/null || cat "$BEST_OVERALL"
    echo
    echo "===== BEST BY PREAMBLE ====="
    column -s, -t < "$BEST_BY_PREAMBLE" 2>/dev/null || cat "$BEST_BY_PREAMBLE"
    echo
    echo "Interpreting results:"
    echo "- Prefer highest rx_ok_unique (unique SEQ decoded) out of tx_sent (ideally == TX_REPEAT)."
    echo "- Low rx_bad matters: too many bad decodes = unstable / ambiguous sync."
    echo "- Dupes indicate the RX is repeatedly rediscovering same packet; not necessarily fatal,"
    echo "  but they correlate with confusing preamble hits / windowing."
    echo
    echo "Files:"
    echo "- Summary CSV: $CSV"
    echo "- Best-by-preamble: $BEST_BY_PREAMBLE"
    echo "- Best-overall: $BEST_OVERALL"
    echo "- Logs: $OUT_DIR/"
  } >> "$REPORT_TXT"
}

# ------------------------------------------------------------
# Sanity checks
# ------------------------------------------------------------

if [[ ! -x "$RX_BIN" ]]; then
  echo "RX binary not found/executable: $RX_BIN" >&2
  exit 1
fi
if [[ ! -x "$TX_BIN" ]]; then
  echo "TX binary not found/executable: $TX_BIN" >&2
  exit 1
fi

echo "Logs: $OUT_DIR"
echo "CSV:  $CSV"
echo "RX:   $RX_BIN"
echo "TX:   $TX_BIN"
echo "TIMEOUT: $TIMEOUT_BIN"
if ((${#STDBUF[@]})); then echo "STDBUF: yes"; else echo "STDBUF: no"; fi
echo "TX_REPEAT=$TX_REPEAT  TX_GAP_MS=$TX_GAP_MS  TX_DEV_INDEX=$TX_DEV_INDEX"
echo

# ------------------------------------------------------------
# Run grid
# ------------------------------------------------------------

for p in "${PREAMBLES[@]}"; do
  for n in "${LENS[@]}"; do
    run_one "$p" "$n"
  done
done

postprocess

echo
echo "Done."
echo "Summary CSV:        $CSV"
echo "Best-by-preamble:   $BEST_BY_PREAMBLE"
echo "Best-overall:       $BEST_OVERALL"
echo "Run report:         $REPORT_TXT"
