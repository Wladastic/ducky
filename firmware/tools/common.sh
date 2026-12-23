set -e
cd "$(dirname "$0")"
FQBN_TRUNK="esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,CDCOnBoot=default"
FQBN_HEAD="esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,CDCOnBoot=cdc"

pick_port() {
  if [ -n "$1" ]; then PORT="$1"; return; fi
  local ports=(/dev/ttyACM* /dev/ttyUSB*)
  ports=($(ls "${ports[@]}" 2>/dev/null || true))
  if [ ${#ports[@]} -eq 0 ]; then echo "No board on USB. Plug it in and run again."; exit 1; fi
  if [ ${#ports[@]} -eq 1 ]; then PORT="${ports[0]}"; echo "Board on $PORT"; return; fi
  echo "Several boards on USB:"
  local i=1; for p in "${ports[@]}"; do echo "  $i) $p"; i=$((i+1)); done
  read -rp "Which one? " n
  PORT="${ports[$((n-1))]}"
  [ -n "$PORT" ] || { echo "No such number."; exit 1; }
}
