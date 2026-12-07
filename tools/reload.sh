#!/bin/sh
# Reload the bwn module without rebooting (run as root).
# Loader tunables (hw.bwn.*) can be set with kenv before running this.
# The module must be loaded by path: a plain "kldload if_bwn" picks the
# stock /boot/kernel module, which has no N-PHY support.
service wpa_supplicant stop wlan0
service dhclient stop wlan0
ifconfig wlan0 destroy 2>/dev/null || true
kldunload if_bwn
kldload /boot/modules/if_bwn.ko
sleep 2
service netif start wlan0
