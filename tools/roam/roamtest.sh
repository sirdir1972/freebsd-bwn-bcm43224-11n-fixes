#!/bin/sh
# roamtest.sh [n] -- alternate wpa_cli roam between the two units, time to COMPLETED
L=/tmp/roamtest.log; : > $L; N=${1:-6}
# usage: A=<bssid1> B=<bssid2> roamtest.sh [n]
A=${A:?set A=<bssid of AP 1>}; B=${B:?set B=<bssid of AP 2>}
wlandebug -i wlan0 +state+auth+assoc+scan >/dev/null
i=0
while [ $i -lt $N ]; do
  wpa_cli -i wlan0 scan >/dev/null; sleep 6
  cur=$(wpa_cli -i wlan0 status | sed -n "s/^bssid=//p")
  [ "$cur" = "$A" ] && t=$B || t=$A
  s=$(date +%s); m0=$(( $(wc -l < /var/log/messages) + 1 ))
  wpa_cli -i wlan0 roam $t >/dev/null
  n=0; while [ $n -lt 60 ]; do
    st=$(wpa_cli -i wlan0 status); b=$(echo "$st" | sed -n 's/^bssid=//p'); w=$(echo "$st" | sed -n 's/^wpa_state=//p')
    [ "$w" = COMPLETED ] && [ "$b" = "$t" ] && break
    sleep 1; n=$((n+1))
  done
  fails=$(tail -n +$m0 /var/log/messages | grep -cE "timed out|DISCONNECTED")
  echo "$(date +%T) $cur -> $t: ${n}s fails=$fails" >> $L
  tail -n +$m0 /var/log/messages | grep -E "wpa_supplicant|wlan0:" | grep -vE "bwn_roamd|dhclient" | cut -c17- >> /tmp/roamtest.detail
  sleep 15
  i=$((i+1))
done
wlandebug -i wlan0 0 >/dev/null
echo DONE >> $L
