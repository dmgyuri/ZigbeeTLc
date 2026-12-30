# ZG-204ZM ágyérzékelő firmware (ZigbeeTLc fork)

Build target: `BOARD_ZG204ZM_BED` (200), board-leírás: `src/board_zg204zm_bed.h`.
Hardver: Tuya ZG-204ZM (TS0601 `_TZE200_juzago6i`), TLSR8258F512ET32 + Skyrelay RC2412FR radar, PIR, 2×AAA.
A logika: `src/bed_logic.c`. Radar-driver: `src/sensor_rc2417.c`, RC2412-es parancskészlettel (`USE_RC2412_CMDS`)
és tápkapcsoló nélküli módban (a radar mindig tápot kap, csak indításkor konfiguráljuk).

Lábkiosztás (kimérve): radar OUT = PA0 (3. láb), radar UART = PB1/PB7 (6/17), PIR = PC1 (21),
gomb = PC3 (23), LED = PD3 (32), fényérzékelő = PB6 (16, még nincs használva), SWS = PA7 (5).

## Működés

1. Nyugalom: a radar áramtalanítva, az MCU alszik, a PIR felébreszti.
2. Minden PIR-jel (fel- és lefutó él) újraindítja a csendidőt (alapértelmezés 60 s).
   Ha mérés közben jön PIR-jel, a mérés megszakad, és a csendidő újraindul.
3. Lejárt csendidő után radarmérés: legfeljebb `sample` mp figyelés a radar OUT lábán
   (`settle` > 0 esetén előtte ennyi mp várakozás). Ha jelenlét van, a mérés azonnal véget ér.
   Ezen a nyákon nincs radar-tápkapcsoló: a radar a saját takarékos ciklusában fut, csak az MCU alszik.
4. Ha van jelenlét: IN_BED. Ha nincs: OFF_BED. IN_BED → OFF_BED csak akkor, ha `confirm` darab
   további mérés (1 s szünettel) is üres ágyat mutat. Zigbee riport csak állapotváltáskor megy.
5. IN_BED állapotban `heartbeat` percenként PIR nélkül is van mérés.
7. Csak radar mód (0x5115, alapból be): OFF_BED-ben a radar jelenlétének kezdete is elindítja a csendidőt; ha a jelenlét előtte megszűnik, nincs mérés. Így IN_BED = kb. 60 mp folyamatos radar-jelenlét, PIR nélkül is.
6. Mivel a radar folyamatosan fut: IN_BED-ben, ha a radar OUT leesik, azonnal mérés indul (nem kell a heartbeatre várni).

A radar `AT+HOLD=10`: az OUT 10 mp-cel az utolsó észlelés után esik le (a várakozást a PIR-csendidő adja).
Tasmotában kapcsold ki a 90 mp-es automatikus occupancy-nullázást: `ZbOccupancy <eszköz>,0`.

Az „ágy” távolsága a radar zónaküszöbeivel áll be. A 2–5 m-es és 5–10 m-es zóna alapból 99 (legkevésbé érzékeny).

## Fényérzékelő (teszt)

A 16-os láb (PB6) feszültségét méri az elemfeszültséghez képest (sötétben a láb = elemfeszültség), és luxra számolva küldi az Illuminance cluster (0x0400) MeasuredValue attribútumaként (ZCL: 10000·log10(lux)+1, 0 = 1 lux alatt). Kalibráció (3,20 V elem): 2 lux = 0,15 V, 13 lux = 0,07 V, 77 lux = 0,03 V; közöttük log-log interpoláció, kívül a szélső meredekséggel. Diagnosztika (0x5114 = 1) alatt a nyers feszültség × 100 megy ki helyette. Mérés 0x511C másodpercenként (alap 10 perc), küldés csak ha a fény több mint 10 %-kal eltér az utoljára küldött értéktől; IN_BED változáskor (0x511D) és gombnyomáskor mindig mér és küld. Diagnosztikában minden mérés kimegy. Tasmota-beállítás nem kell hozzá.

## On/Off (Tasmota "Power")

Az On/Off cluster (0x0006) állapota = IN_BED (ON = ágyban, OFF = nincs ágyban), így a Tasmota főoldalán látszik az utolsó állapot. Állapotváltáskor és gombnyomáskor megy ki, Tasmota-beállítás nélkül. A Tasmotából küldött On/Off parancs nem állít semmit: a szenzor a valódi állapotot küldi vissza.

## Radar-kalibráció ágy alá szereléshez

3 rövid gombnyomás (max. ~0,8 mp-enként) indítja, legfeljebb 2 percig tart.
- 0–5 mp: lépj ki a radar látóteréből (2 m-en kívülre), ilyenkor még nem mér.
- Üres ágy fázis (LED lassan lélegzik, 3 mp-es ütem): először megvárja, hogy a radar 40-es küszöbnél 3 mp-ig folyamatosan üreset mutasson (ha 30 mp alatt nem, 99-cel vár tovább), csak utána keres. megkeresi a legérzékenyebb R1TH-t, aminél a radar üreset jelez (E). Addig nem lép tovább, amíg a radar ténylegesen üreset nem jelentett.
- Foglalt ágy fázis (LED gyorsan lélegzik, 1 mp-es ütem): ekkor feküdj be. Megvárja, amíg a radar E küszöbbel jelenlétet jelez, utána megkeresi a legkevésbé érzékeny R1TH-t, ami még érzékel (O). Maradj nyugton a végéig.
- Minden próba után megvárja a radar „RUN” válaszát (újra mér), csak utána figyeli a kimenetet.
- Eredmény: R1TH (0x5102) = E + (O − E)/8, MR1TH (0x5101) = R1TH · 4/3, R1TH legfeljebb 19 (a gyári firmware legkevésbé érzékeny szintje), elmentve és elküldve (0x511E–0x5120, 0x5102).
- LED a végén: 1 hosszú villanás = jó, 2 = kicsi a különbség (alkalmazva, érdemes ellenőrizni), 10 gyors = 2 percen belül nem sikerült (régi értékek maradnak).

## Elemállapot bekapcsoláskor

Elem behelyezése után a LED az elemfeszültséget villogja: 3,2 V vagy több = 4 villanás (új elem), 2,8 V vagy kevesebb = 1 villanás (kimerült), közte arányosan. Párosítatlan eszközön a párosítási villogás felülírja.

## Gomb és párosítás

- Rövid gombnyomás: az Occupancy (0x0406/0x0000) mindig elmegy, Tasmota-beállítás nélkül is (ha nincs bind, a koordinátornak), az akkumulátor-adatokkal együtt.
- Hosszú nyomás (kb. 7 mp) vagy első indítás programozás után: gyári alaphelyzet, majd 46 mp párosítási ablak (az első 6 mp a módválasztásé, lásd PRESENCE üzemmód). Ezalatt a LED villog, az eszköz nem alszik el, és 3 mp-enként újrapróbálja a csatlakozást. Sikeres join után 1 lassú villanás (BED) vagy 2 (PRESENCE). Ha a 46 mp sikertelenül letelik, a villogás megszűnik, a csatlakozás leáll, az eszköz alszik. Ilyenkor (és ha egy párosított eszköz elvesztette a hálózatot) kb. 15 mp-enként egy nagyon rövid felvillanás marad.
- Párosítatlan eszközön rövid gombnyomás: új 46 mp-es párosítási ablak.

## PRESENCE üzemmód (v0159-től, gombkezelés: v0160)

Ugyanaz a firmware ágyérzékelőként (BED) vagy szobai jelenlétérzékelőként (PRESENCE) is működik. A módot a párosításkor kell kiválasztani:

1. Indítsd a párosítást (hosszú gombnyomás kb. 7 mp-ig, majd engedd el), és várd meg a villogást. A LED az aktuális módot mutatja: gyors villogás = BED, hosszú felvillanások (0,9 mp be, 0,1 mp ki) = PRESENCE.
2. Az első 6 mp-ben: **1 rövid nyomás = BED**, **2 rövid nyomás = PRESENCE** (legfeljebb 2 mp szünettel), nincs nyomás = marad az eddigi mód (új eszközön BED). A LED átvált a választott módra, és a csatlakozás indul; nyomás nélkül 6 mp után. Egy nyomásnál 2 mp-ig vár az esetleges másodikra.
3. Sikeres join: 1 lassú villanás = BED, 2 = PRESENCE.

- Az ablak 46 mp (6 mp választás + 40 mp csatlakozás). A választás 6 mp után is hat, amíg az eszköz nem csatlakozott. Ha a párosítási ablakot rövid gombnyomás nyitotta meg, az a nyomás nem számít bele.
- A választott mód azonnal elmentődik, és új join, elemcsere, újracsatlakozás és új firmware után is megmarad. Csak a teljes gyári visszaállítás (15 mp-es nyomás) állítja BED-re. Módváltáskor a beállítások az új mód alapértékeire állnak.
- Modellnév (Basic 0x0005): `ZG-204ZM-bed` vagy `ZG-204ZM-presence`. A bed.zb ezért PRESENCE módban nem érvényes: az Occupancy eredeti nevén látszik. Kapcsold ki a Tasmota automatikus nullázását: `ZbOccupancy <eszköz>,0`.
- Jelentés: Occupancy (0x0406/0x0000), Illuminance (0x0400) és Power (0x0006, ugyanaz az állapot), ugyanúgy nyugtázva és újraküldve, mint BED módban.
- Belépés: 60 mp jelenlét után (20 mp-nél rövidebb kiesés nem szakítja meg). Kilépés: kb. 60 mp (kb. 10 mp radartartás + 45 mp + 3 mp ellenőrzés). A kilépés utáni 15 percben (0x5128) az újra megjelenő jelenlét pár mp alatt jelez.
- Csak a radar dönt, a PIR-t ez a mód nem használja (a PIR-élek újraindítanák a belépési időt, így egy mozgó ember sosem számítana jelenlétnek).
- Hatótáv: az 1. (0–2 m) és a 2. (2–5 m) radarzóna él, a 3. (5–10 m) nem. Eltérő alapértékek: 0x5103 = 10, 0x5104 = 6 (kisebb = érzékenyebb), 0x5127 = 45, 0x5113 = 0, 0x5129 = 0. A 2. zóna értékei a radar leírásából valók, hardveren még nem ellenőrzöttek.
- A 3 gombnyomásos kalibráció PRESENCE módban ki van kapcsolva (ágyhoz való, csak az 1. zónát állítja).
- 0x513D (uint8, csak olvasható): 0 = BED, 1 = PRESENCE; a gombnyomásos jelentésben, a 0x5103 és 0x5104 értékkel együtt.
- Mindkét módban új: párosítatlan eszköz a radart csak a sikeres join után konfigurálja (egyszer, a választott módhoz).

## Zigbee attribútumok (Occupancy Sensing cluster 0x0406, endpoint 1)

| Attr | Típus | Jelentés | Alap |
|---|---|---|---|
| 0x0000 | bitmap8 | bit0 = IN_BED (riportolt) | – |
| 0x0010 | uint16 | PIR csendidő mérés előtt, mp | 60 |
| 0x5101–0x5106 | uint8 | radar zónaküszöbök (Z1 mozgás/álló, Z2…, Z3…), 0..99; 0x5101 = AT+MR1TH (0 = kikapcsolva, 1000-et küld) | 14/12/99/99/99/99 |
| 0x5108 | bool | radar engedélyezve | 1 |
| 0x5109 | bool | LED villog PIR-re | 0 |
| 0x5110 | uint16 | heartbeat IN_BED-ben, perc (1..1440) | 30 |
| 0x5111 | uint8 | settle, mp (0..30) | 0 |
| 0x5112 | uint8 | sample ablak, mp (1..60) | 3 |
| 0x5113 | uint8 | extra megerősítő mérés OFF_BED előtt (0..5) | 1 |
| 0x5115 | bool | csak radar: a radar jelenléte is indítja a csendidőt, PIR nélkül is működik | 1 |
| 0x5116 | uint16 | AT+FTIME, ms (0 = alap) | 500 |
| 0x5117 | uint16 | AT+STIME, ms (0 = alap) | 1000 (gyári: 200; üres szobában 1000 ms ~ötödére csökkenti a radar áramát) |
| 0x5118 | uint16 | AT+HOLD, mp (0 = alap) | 10 |
| 0x5119 | uint16 | AT+R1 (zóna 1 határa; 0 = nem küldi). Mértékegysége nem ismert: 250-nel (v0145) az eszköz nem érzékelt; csak teszthez, a 0x512C-vel együtt | 0 |
| 0x511A | uint8 | AT+ONTH (0 = alap) | 1 |
| 0x511B | bool | AT+RESET a konfiguráció végén (a gyári fw nem küldi, nem ellenőrzött) | 0 |
| 0x511C | uint16 | fényérzékelő (16-os láb, PB6) mérési periódusa, mp (0 = ki, min. 5); küldés csak 10 %-nál nagyobb változásnál | 600 |
| 0x511D | bool | mérés és küldés IN_BED/OFF_BED változáskor is (a változástól függetlenül) | 1 |
| 0x511E | uint8 | kalibráció eredménye (csak olvasható): 0 nem volt, 1 jó, 2 kicsi a különbség (alkalmazva), 3 sikertelen (nem alkalmazva) | 0 |
| 0x511F | uint8 | kalibráció: legérzékenyebb R1TH üres ágynál téves jelzés nélkül | 0 |
| 0x5120 | uint8 | kalibráció: legkevésbé érzékeny R1TH, ami még érzékeli a fekvő embert (0 = egyik sem) | 0 |
| 0x5123 | uint8 | kalibráció állapota, változáskor elküldve: 1 üres ágy fázis, 2 foglalt fázis, 100 kész, 0 sikertelen (bed.zb: Humidity) | 0 |
| 0x5124 | uint8 | AT+CFAR (kísérleti, a parancsnév a radar bekapcsolási listájából kikövetkeztetve), 0 = nem küldi | 0 |
| 0x5125 | uint8 | AT+NMF (kísérleti, ugyanígy), 0 = nem küldi | 0 |
| 0x5126 | char string | kalibrációs napló: „w<mp>” = mikor lett csendes a radar, utána lépésenként „küszöb:%”, „|” után a foglalt rész | – |
| 0x5127 | uint16 | IN_BED-ben a radar kimenetének ennyi mp-ig folyamatosan alacsonynak kell lennie, mielőtt az OFF_BED-ellenőrzés indul (mozdulatlan alvót a radar időnként elveszít) | 30 |
| 0x5128 | uint8 | OFF_BED után ennyi percig a radar jelenléte azonnal ellenőrzést indít (nincs 60 mp-es csendidő), így egy tévesen kiesett alvó gyorsan visszakerül IN_BED-be; 0 = ki | 15 |
| 0x5129 | uint8 | OFF_BED-ellenőrzés, perc: ha IN_BED-ben a mérés üres ágyat talál, az OFF_BED csak ennyi perc jelenlét nélküli figyelés után jön (v0152-től a radar beállításai nem változnak közben); 0 = ki | 2 |
| 0x512A | uint8 | v0152-től nem használt (v0145–v0151: R1TH az ellenőrzés alatt) | 0 |
| 0x512B | uint8 | jelenlét az ellenőrzés alatt = a radar kimenete az utolsó 30 másodpercenkénti mintából legalább ennyiben magas (1..30) | 5 |
| 0x512C | uint8 | az AT+R1 parancs válasza a legutóbbi teljes konfigurációnál (csak olvasható): 0 nem ment ki, 1 OK, 2 nem jött OK | – |
| 0x512D | uint8 | ellenőrzés fut (csak olvasható, változáskor elküldve): 0 nem, 1 igen | 0 |
| 0x512E | uint8 | radar hiba (csak olvasható, változáskor nyugtázva elküldve): 0 = válaszol, 1 = egy konfigurálásnál (indulás, átírás, kalibrálás) nem válaszolt, vagy (v0154-től) utána AT+RESET-tel sem tért vissza mérésbe (nincs „RUN”). v0153-tól nincs külön AT-ellenőrzés (v0150–v0152: 30 percenként / gombnyomásra; már egyetlen futás közbeni AT is elronthatja a radar parancsfogadását) | 0 |
| 0x512F | uint8 | v0154-től: 1 = egy konfigurálás után elmaradt a „RUN” (a radar parancsmódban maradt, nem mért), és az azonnali AT+RESET visszahozta; 2 = (csak FET-es firmware, v0155) áramtalanítás hozta vissza; 255 = az AT+RESET sem hozta vissza (ekkor 512E = 1). Minden konfigurálás (indulás, beállítás írása, kalibrálási lépés) után 8 mp-ig figyeli a RUN-t; máskor nem szól a radarhoz. (v0151–v0152: helyreállítási kör eredménye) | 0 |
| 0x5114 | bool | diagnosztika: 0x0000 bit1 = PIR, bit2 = radar OUT élőben (nem mentődik) | 0 |

Tasmota példák (a `0x1234` helyére az eszköz címe vagy neve kerül):

```
ZbSend {"Device":"0x1234","Write":{"0406/0010":60}}
ZbSend {"Device":"0x1234","Write":{"0406/5110%21":30}}   # saját attribútumnál típus kell: %10 bool, %20 uint8, %21 uint16
ZbSend {"Device":"0x1234","Write":{"0406/5109%10":1}}    # LED villog PIR-re (teszteléshez)
ZbSend {"Device":"0x1234","Read":{"0406/0000":1}}
ZbBind {"Device":"0x1234","Cluster":"0x0406"}
```

### Radar-terhelési teszt (külön tesztfirmware: ZG204ZM_BED_STRESS_*.bin, NEM normál használatra)

Build: `make_bed_stress.sh`. 30 mp-enként elküld egy AT-sorozatot a radarnak; a sorozat a 0x5132-vel választható (uint8, mentve, a módváltás után vedd ki az elemet 1 percre):
1 = csak „AT”; 2 = „AT” + AT+RESET; 3 = „AT” + AT+ONTH mindig ugyanazzal az értékkel; 4 = „AT” + AT+HOLD felváltva 10/11; 5 (alap) = az OFF_BED-ellenőrzés be/ki sorozata, mint a v0145–v0151-ben (AT, HOLD, MR1TH, R1TH, STIME, ONTH); 6 = 5 + AT+RESET a végén; 7 = 5 lassú időzítéssel (300 ms a parancsok között, 500 ms STOP után); 8 = 1, de az „AT” előtt egy ébresztő üres sor és 100 ms szünet. 9 = 1, de az MCU UART-ja az első sorozattól végig bekapcsolva marad (a PB1 láb nem vált vissza bemenetre); ehhez az MCU nem alszik. 10 / 11 = 1, de ha a sorozat után 8 mp-en belül nem jön „RUN” (a radar parancsmódban maradt, nem mér), azonnal küld egy AT+RESET-et (10) vagy AT+ONTH-t (11), és újabb 8 mp-ig várja a RUN-t; ha az sem jön, hiba (a teszt leáll). 0x5134 = hányszor maradt el a RUN, 0x5135 = ebből hányszor hozta vissza a mentő parancs (mindkettő a gombnyomásos jelentésben is).

**v0155:** bekapcsoláskor (elem behelyezése) az első parancs csak a radar indulási kiírásának vége után megy (300 ms csend, legalább 1,5 mp, legfeljebb 5 mp): a kiírás közben kapott „AT” megsüketítheti a radart (FET-es teszt 2026-12-23).

**FET-es normál firmware** (`make_bed_fet.sh`, `ZG204ZM_BED_FET_*.bin`, csak a FET-módosítással: gate a 22-es lábon, felhúzó ≥ 1 MΩ): ha konfigurálás után (indulás, beállítás írása, kalibrálás vége) a radar süket, vagy az AT+RESET után sem jön RUN, áramtalanítja (1, 3, 10 mp), legfeljebb kétszer egymás után; utána 512E = 1. Mérés közben nem szól a radarhoz.

**v0156 (FET: v0157) – ágyállapot kézbesítése:** az Occupancy és On/Off keret addig megy újra, amíg MINDKETTŐRE meg nem jön a koordinátor APS-nyugtája, korlát nélkül: 15 mp, 30 mp, 60 mp … legfeljebb 5 percenként, akkor is, ha épp nincs hálózat (újracsatlakozás után megy), vagy ha egy keretre semmilyen visszajelzés nem jött. Újabb állapot a régit váltja. (v0143–v0155: legfeljebb 8 újraküldés, ~2 perc, és hálózat nélkül el sem ment.) 0x513C (uint16) = hányszor kellett újraküldeni (gombnyomásos jelentésben, elemcserekor nullázódik).

**v0161 – gyorsabb visszacsatlakozás hálózatvesztés után:** a próbák 0; 0,5; 1,5; 3,5; 8,5 percnél, utána 5 percenként jönnek (eddig 30 percre ritkultak). Új ágyállapot soron kívüli próbát indít, de legkorábban 2 perccel az előző után. Visszacsatlakozás után a még nem nyugtázott állapot 2 mp múlva megy. Minden csatornát a 4., majd minden 12. próba néz végig (kb. óránként). 0x513E (uint16, csak olvasható) = hányszor veszett el a hálózat bekapcsolás óta (gombnyomásos jelentésben, elemcserekor nullázódik).

**FET-es v0156:** (1) 30 percenként 6 mp-ig hallgatja a radar soros vonalát (nem küld semmit); mérés közben a radar nem ír semmit, ha mégis (pl. ismételt „RUN”), lefagyott → áramtalanítás és konfigurálás. (2) Ha 24 órán át nem volt normál ágyciklus (legalább 1 óra IN_BED, utána OFF_BED), megelőző újraindítás (áramtalanítás + konfigurálás); ha volt ilyen ciklus, nincs újraindítás. 0x513A (uint16) = hibából adódó áramtalanítások száma (konfigurálás után vagy a hallgatás miatt), 0x513B (uint16) = megelőző újraindítások száma; mindkettő a gombnyomásos jelentésben, elemcserekor nullázódik. Beállítás írásakor a FET-es firmware is áramtalanítja és újrakonfigurálja a radart. Gate felhúzó: 4,7–10 MΩ javasolt (1 MΩ-on alvás közben ~3 µA folyik a belső lehúzón át).

**FET-es v0162–v0163:** a radar áramtalanítása 3 mp (ha nem segít: 6, majd 10 mp; eddig 1, 3, 10). Új: ha a radar kimenete (OUT) 8 órán át (v0162: 12 óra) változatlanul foglaltat jelez (a 10 perces ütem miatt legfeljebb 8 óra 10 percnél), áramtalanítás + konfigurálás, és ha továbbra is változatlan, 8 óránként újra. Az OUT bármilyen változása, az IN_BED-et nem érintő rövid kiesés is, újraindítja a 8 órát, mert azt mutatja, hogy a radar működik. A 24 órás szabály marad. Az újraindítás alatt és utána 8 mp-ig a radar jelét nem veszi figyelembe, az állapot marad; ha az ágy valóban üres, a szokásos úton (0x5127 várakozás, ellenőrzés, 0x5129 ellenőrző idő) kb. 3 perc múlva OFF_BED lesz. PRESENCE módban is érvényes. 0x513F (uint16) = ilyen (8 órás) újraindítások száma, a gombnyomásos jelentésben, elemcserekor nullázódik.

**FET-es v0164:** ugyanez az újraindítás akkor is, ha a radar kimenete 18 órán át (legfeljebb 18 óra 10 perc) változatlanul szabadot jelez (OFF_BED-ben ragadt radar), utána 18 óránként újra. Az OUT bármilyen változása ezt is újraindítja. A 0x513F a 8 és a 18 órás újraindításokat együtt számolja.

**FET-es stresszteszt** (`make_bed_stress_fet.sh`, `ZG204ZM_BED_STRESS_FET_*.bin`, csak a hardver-módosítással!): P-FET a radar tápjának pozitív ágában, gate a 22-es lábon (PC2), alacsony = radar be. A gate felhúzó ellenállása legyen ≥ 1 MΩ (100 kΩ nem jó: alvás közben a belső 100 kΩ-os lehúzó tartja alacsonyan a gate-et, a kettő együtt félútra húzná). 12-es mód (`"0406/5132%20":12`): 30 mp-enként „AT”, hiányzó RUN esetén AT+RESET (mint a 10-es); ha a radar megsüketül vagy az AT+RESET sem hozza vissza, áramtalanítja a radart 0x5136 ms-ig (uint16, alap 1000, nem mentődik: elemcsere után újra kell írni, `"0406/5136%21":3000`), majd teljes konfiguráció (legfeljebb 3-szor), és a teszt folytatódik. Kikapcsolt radarnál a TX/RX lábakon nincs felhúzás (ne táplálja a radart az I/O lábakon át). 0x5137 = hibák száma, 0x5138 = ebből hányat javított az áramtalanítás; ha egyik sem segít, a teszt leáll (villogás). v0158-tól: bekapcsolás után az első parancs csak akkor megy, ha a radar indulási kiírása véget ért (300 ms csend, legalább 1,5 mp, legfeljebb 5 mp a bekapcsolástól); a próbák kikapcsolási ideje nő: 5136 × 1, × 3, × 10. 0x5139 (uint32) = hibánként egy számjegy: hányadik próba javította (1–3), 0 = egyik sem; pl. 120 = 1. hiba az 1., 2. hiba a 2. próbára javult, a 3. nem.
Minden parancsnál OK-ra vár (max 600 ms, 3 próba; STOP/ERR után 6), a sorozat végén a RUN-ra (max 8 s). Ha a sorozat első „AT”-jére nem jön OK/STOP/ERR (néma vagy csak RUN-t ismétel), a teszt leáll, nem éleszt, a LED 10 mp-enként felvillan. 0x5130 = elküldött sorozatok, 0x5131 = hány mp-cel az indulás után akadt el, 0x5133 = a radartól kapott utolsó 32 karakter (| = sorvég; fagyáskor és gombnyomás utáni riportban is). Az AT-ellenőrzés és a helyreállítás ki van kapcsolva.

### OFF_BED-ellenőrzés (v0145-től, v0152-től radarparancs nélkül)

Ha IN_BED-ben a radar elveszíti az alvót, és az ellenőrző mérés is üres ágyat talál, az OFF_BED nem jön azonnal: a firmware 0x5129 percig (alap: 2) másodpercenként figyeli a radar kimenetét. Ha 30 mp-en belül legalább 0x512B mintában jelenlétet lát, marad az IN_BED. Ha nem, jön az OFF_BED. A v0145–v0151 ilyenkor érzékenyebb beállításra kapcsolta a radart; minden ilyen átkonfigurálás kb. 5 mp-ig 7–8 mA-t vett fel, és a radarok lefagytak (mérés 2026-12-23), ezért ez kikerült. A radarral csak induláskor, kalibráláskor, beállítás-átíráskor és gombnyomás után beszél a firmware.

Teszt: feküdj be, várd meg az IN_BED-et, kelj fel, és menj ki a szobából. Az OFF_BED kb. 3 perc múlva jön (30 mp csend + mérés + 2 perc).

### Alapértékek minden flashelés után (v0144-től)

Minden új firmware-build az első indításkor a táblázat alapértékeivel indul, a korábban beírt beállításokat (és a kalibráció eredményét) nem veszi át. A Zigbee-párosítás megmarad. Ugyanazon a builden belül a beírt értékek elemcsere után is megmaradnak.

### Ágyállapot nyugtázva (v0143-tól)

IN_BED/OFF_BED változáskor az Occupancy (0x0406/0x0000) és az On/Off közvetlenül, APS-nyugtázással megy ki (a stack kb. 3-szor ismétel). Ha így sem jön nyugta, az eszköz 15 mp-enként újraküldi az aktuális állapotot, legfeljebb 8-szor (kb. 2 percig). A riporttábla ugyanezt nem küldi el még egyszer nyugtázás nélkül.

### Beállítások olvasása és írása (v0142-től)

Az eszköz alszik, és csak 20 mp-enként kérdezi le a szülőjét (koordinátor vagy router), a szülő viszont csak néhány másodpercig tartja meg a neki szóló üzenetet. Ezért egy magában kiadott Read vagy Write többnyire elvész. Helyette:

1. Nyomd meg röviden a gombot. Utána 60 mp-ig másodpercenként kérdez le az eszköz, ilyenkor a Read és a Write megbízhatóan célba ér. Minden beérkező parancs további 30 mp-cel hosszabbítja ezt az ablakot.
2. A gombnyomás után 2 mp-cel az eszköz magától elküldi az összes beállítást három riportban (0x5101, 0x5102, TRITH, radar-időzítések, CFAR/NMF; 0x0010, 0x5110–0x5115, 0x5127, 0x5128; fény és kalibráció). Tasmotában ezek a ZbReceived sorokban `"0406/5102":12` formában látszanak, Read nélkül.
3. Bármely 0x0406-os Write után 1 mp-cel ugyanez a riport újra elmegy, így látszik, hogy az írás tényleg tárolódott.

A radar-paraméterek (0x5101–0x5106, 0x5116–0x511B, TRITH) írása után 3 mp-cel a firmware újraküldi a teljes AT-konfigurációt a radarnak (a soros vonalon, 17-es láb, látszik a válasz: OK vagy hiba).

## Build (Linux)

```
mkdir SDK_z && unzip tools/SDK_z.zip -d SDK_z
tar xjf tools/linux/tc32_gcc_v2.0.tar.bz2 -C tools/linux
./make_bed.sh        # -> bin/ZG204ZM_BED_v0161.bin
```

## Flashelés

A Tasmota nem tud OTA-t küldeni végeszközre, ezért SWS vezetékes flashelés kell (PA7/SWS, GND, VCC).
**Előtte mentsd le a gyári firmware-t (teljes 512 KB flash).** Csak ezzel lehet visszaállni.
