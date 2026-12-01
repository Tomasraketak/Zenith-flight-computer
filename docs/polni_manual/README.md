# Polní manuál Zenith (raketa Sapphire · pozemní stanice · rampa)

**[Zenith_polni_manual.pdf](Zenith_polni_manual.pdf)** – manuál pro přípravu ke startu a provoz v poli:
architektura, časová osa letu, bezpečnost, zaškrtávací postupy (vybavení, stanoviště a rampa,
raketa, pozemní stanice, odpočet, po startu), signalizace LED / bzučák / OLED, jak fungují
navigace, padáky, odpočet a komunikace, hledání závad podle příznaku, dekódování kódů,
parametry, zapojení a známá omezení. Stejná struktura a vzhled jako manuál Daidalosu.

Zdroj je HTML v `parts/` (jedna část = jeden soubor, grafika jako vložené SVG). Přestavba PDF
(Chromium přes Playwright, fonty Inter a JetBrains Mono, `pdftotext` pro čísla stran v obsahu):

```bash
node docs/polni_manual/build.mjs
```

Po změně firmwaru, která mění chování popsané v manuálu (stavy, LED, parametry, časování,
kódy chyb), uprav příslušný soubor v `parts/` a PDF přestav. Fakta pocházejí z kódu tohoto repa,
repa [GroundStation](https://github.com/Tomasraketak/GroundStation) (sjednocená stanice) a
[RampaCode](https://github.com/Tomasraketak/RampaCode) (rampa).
