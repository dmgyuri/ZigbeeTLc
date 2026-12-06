# ZG-204ZM ágyérzékelő firmware (ZigbeeTLc fork)

Build target: `BOARD_ZG204ZM_BED` (200). Hardver: HOBEIAN/Tuya ZG-204ZM (és ZG-204ZS V5.2),
TLSR8258 + Skyrelay RC24xx radar (a modulon RC2412FR felirat), PIR, fényérzékelő, 2×AAA.
A logika: `src/bed_logic.c`. A radar-driver változatlanul az upstream `src/sensor_rc2417.c`.

## Működés

1. Nyugalom: a radar áramtalanítva, az MCU alszik, a PIR felébreszti.
2. Minden PIR-jel (fel- és lefutó él) újraindítja a csendidőt (alapértelmezés 60 s).
   Ha mérés közben jön PIR-jel, a mérés megszakad, és a csendidő újraindul.
3. Lejárt csendidő után radarmérés: bekapcsolás és konfigurálás (kb. 3,5 s, ez egyben a bemelegedés),
   utána `settle` mp várakozás, majd legfeljebb `sample` mp figyelés a radar OUT lábán.
   Ha jelenlét van, a mérés azonnal véget ér. A végén a radar áramtalanítva.
4. Ha van jelenlét: IN_BED. Ha nincs: OFF_BED. IN_BED → OFF_BED csak akkor, ha `confirm` darab
   további mérés (1 s szünettel) is üres ágyat mutat. Zigbee riport csak állapotváltáskor megy.
5. IN_BED állapotban `heartbeat` percenként PIR nélkül is van mérés.

Az „ágy” távolsága a radar zónaküszöbeivel áll be. A 2–5 m-es és 5–10 m-es zóna alapból 99 (legkevésbé érzékeny).

## Zigbee attribútumok (Occupancy Sensing cluster 0x0406, endpoint 1)

| Attr | Típus | Jelentés | Alap |
|---|---|---|---|
| 0x0000 | bitmap8 | bit0 = IN_BED (riportolt) | – |
| 0x0010 | uint16 | PIR csendidő mérés előtt, mp | 60 |
| 0x5101–0x5106 | uint8 | radar zónaküszöbök (Z1 mozgás/álló, Z2…, Z3…), 0..99 | 14/2/99/99/99/99 |
| 0x5108 | bool | radar engedélyezve | 1 |
| 0x5109 | bool | LED villog PIR-re | 0 |
| 0x5110 | uint16 | heartbeat IN_BED-ben, perc (1..1440) | 30 |
| 0x5111 | uint8 | settle, mp (0..30) | 2 |
| 0x5112 | uint8 | sample ablak, mp (1..60) | 3 |
| 0x5113 | uint8 | extra megerősítő mérés OFF_BED előtt (0..5) | 1 |

Tasmota példák (a `0x1234` helyére az eszköz címe vagy neve kerül):

```
ZbSend {"Device":"0x1234","Write":{"0406/0010":60}}
ZbSend {"Device":"0x1234","Write":{"0406/5110":30}}
ZbSend {"Device":"0x1234","Read":{"0406/0000":1}}
ZbBind {"Device":"0x1234","Cluster":"0x0406"}
```

## Build (Linux)

```
mkdir SDK_z && unzip tools/SDK_z.zip -d SDK_z
tar xjf tools/linux/tc32_gcc_v2.0.tar.bz2 -C tools/linux
./make_bed.sh        # -> bin/ZG204ZM_BED_v0141.bin
```

## Flashelés

A Tasmota nem tud OTA-t küldeni végeszközre, ezért SWS vezetékes flashelés kell (PA7/SWS, GND, VCC).
**Előtte mentsd le a gyári firmware-t (teljes 512 KB flash).** Csak ezzel lehet visszaállni.
