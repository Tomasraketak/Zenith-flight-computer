# Zenith — výrobní soubory (export 2026-12-24)

Finální produkční verze desky, export z EasyEDA Pro (deska `PCB1_1`, 4 vrstvy, 55 × 100 mm,
bílá maska, černý potisk, HASL).

| Soubor | Obsah | K čemu |
|---|---|---|
| `Zenith_2026-12-24_Gerber.zip` | Gerbery + vrtání + test flying probe | výroba DPS |
| `Zenith_2026-12-24_BOM.xlsx` | kusovník, 55 řádků, čísla LCSC | osazení |
| `Zenith_2026-12-24_PickAndPlace.xlsx` | souřadnice a natočení součástek | osazení |
| `Zenith_2026-12-24_Netlist.enet` | netlist, 176 součástek | kontrola proti firmwaru |
| `Zenith_2026-12-24_EasyEDA-Pro.epro2` | schéma + PCB | úpravy v EasyEDA Pro |
| `Zenith_2026-12-24_3D.step.zip` | 3D model včetně modulů (rozbalený 55 MB) | mechanika, CAD |

![Horní strana](../../docs/img/zenith_top.jpg)
![Spodní strana](../../docs/img/zenith_bottom.jpg)

Další pohledy: [galerie renderů](../../docs/RENDERY.md).

Rendery vznikly ze STEP modelu a z Gerberů (měď, maska, potisk).
Pico 2 W (`M`) a XIAO RP2350 (`POS`) v exportu z EasyEDA chyběly a do STEP modelu jsou doplněné:
Pico podle výkresu v datasheetu s díly z oficiálního modelu Pico 2 (licence MIT, text je v zipu),
XIAO podle rozměrů 21 × 17,8 mm a fotky výrobce. Výšky krytů a drobné součástky na modulech jsou přibližné.

Osazuje se **Raspberry Pi Pico 2 W** (v BOM je Pico 2, vývody má stejné). Firmware Wi-Fi nepoužívá,
v Arduino IDE proto zůstává deska *Raspberry Pi Pico 2* (`rpipico2`).

## Co bylo zkontrolováno proti firmwaru

- všechny piny Pico 2 a XIAO RP2350: stejné sítě jako `zenith_netlist_v2_8.txt` a jako konstanty v kódu
- adresy I²C (0x40, 0x41, 0x48, 0x46, 0x30), bočník 5 mΩ, děliče 100k/47k, R28 10k
- natočení IMU a magnetometru → mapa os `{1, 2, -3}` (`TriSenseZenith.h`)

Měď v Gerberech (šířky cest, izolační mezery) v této kontrole **nebyla**.

## Změny proti v2.8

- **Jiné názvy konektorů, hlavně J7: dřív PYRO1, teď breakwire 2.** Tabulka je v
  [`docs/PINOUT.md`](../../docs/PINOUT.md).
- Pyro a breakwire konektory jsou Phoenix PTSM 1770885.
- Nové I²C konektory I2CM (sběrnice Masteru) a I2CP (sběrnice Position). I2CP má napájení z 3V3_COM,
  ale pull-upy a senzory té sběrnice jsou na 3V3_NAV.
- Q1, Q3, Q8, Q9: FDS6675BZ místo AO4407A. LDO 3V3_NAV: U3 NCP163 místo U8 ME6211.
- SW2 je posuvný přepínač MST22D18G2 místo otočného.
- V BOM nemá `POS` (XIAO) číslo LCSC a řádek J1–J4, J7 nemá vyplněného dodavatele (číslo dílu C3818639).
