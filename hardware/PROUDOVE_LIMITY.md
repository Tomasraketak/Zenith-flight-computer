# Zenith v2.8 – bezpečné proudy (PCB export 2026-11-30)

Spočítáno z mědi v Gerberech (nejužší místo cesty mezi piny) a z parametrů součástek.
Napětí: 2S LiPo, max. 8,4 V. Deska 4 vrstvy, vnější měď 1 oz, vnitřní 0,5 oz (výchozí JLC).
Zdrojový netlist: [`zenith_netlist_v2_8.txt`](zenith_netlist_v2_8.txt). Produkční deska
(2026-12-24, [`production/`](production/)) má jiné názvy konektorů a místo AO4407A tranzistory
FDS6675BZ (Q1, Q3, Q8, Q9); šířky cest v jejích Gerberech **nebyly znovu přepočítány**.

| Výstup | Bezpečně trvale | Krátce | Co to omezuje |
|---|---|---|---|
| Pyro, 1 kanál (J1, J2, J3; ve v2.8 J7, J12, J13) | 2,5 A s palníkem ~1 Ω | max. 3,6 A (zkrat palníku) | odpory 2× 4,7 Ω 2512 paralelně = 2,35 Ω; FIRE puls ≤ 0,5 s, ideálně 100–200 ms (při zkratu ~15 W na odpor s ratingem 2 W) |
| Pyro, 3 kanály naráz | – | ~11 A po dobu pulsu | Q3 FDS6675BZ, PYRO_RAIL plocha 1,4–1,8 mm + In2 |
| Servo, 1 konektor (J10, J11) | 2 A (3 A po přepojení pinů na Direct) | 3 A (5 A po přepojení) | kolíky lišty 2,54 mm ~3 A; GND/VSERVO piny jsou do roviny jen přes 4 termální můstky 0,254 mm |
| Serva celkem (VSERVO) | ≤ 5 A (≤ 8 A po úpravě) | 8–10 A (~15 A po úpravě) | cesta VBAT 2,5–3 mm, Q9 FDS6675BZ (max. 13 mΩ při −10 V), bočník R9 5 mΩ 2 W |
| Kamera (J5, 5V_CAM) | ≤ 1,5 A | 2 A | spínač U9 TPS22918 2 A, JST PH 2 A; zbytek 5V větve (buck 3 A, mux TPS2116 2,5 A, z rampy F1 2 A) bere Pico+XIAO+LoRa+GPS ~0,5 A |
| 5V z rampy (CN1) | 2 A | – | PTC F1 1206L200 |

Nejužší místa výkonových cest: XT60+ → Q1 4,1 mm, Q1 → Q8 4,0, Q8 → R9 3,0, R9 → Q3 3,0, → Q9 2,5, → U4 1,5,
PYRO_RAIL → R51–R56 1,4–1,8, odpory → svorky 1,5, svorky → drainy Q5–Q7 1,5, VSERVO → J10 2,5, SW uzel 1,1 (+ 2 mm bottom).

Poznámky:
- „Po úpravě“ = GND a VSERVO piny J10/J11 připojené do ploch napřímo (Direct, bez termálu).
- Baterie 2S 900 mAh 25C dá ~22 A; 400 mAh by ve špičkách serv nestačila.
- Q6/Q7 mají do GND jen jednu via 0,3 mm – na puls FIRE stačí, při trvale sepnutém FIRE je to slabé místo.
