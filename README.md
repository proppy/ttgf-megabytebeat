![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg)

# Bytebeat's Mega Hits 2011 (EP)

- [Read the documentation for project](docs/info.md)

```
░█▀▄░█░█░▀█▀░█▀▀░█▀▄░█▀▀░█▀█░▀█▀░▀░█▀▀
░█▀▄░░█░░░█░░█▀▀░█▀▄░█▀▀░█▀█░░█░░░░▀▀█
░▀▀░░░▀░░░▀░░▀▀▀░▀▀░░▀▀▀░▀░▀░░▀░░░░▀▀▀
       • ▌ ▄ ·. ▄▄▄ . ▄▄ •  ▄▄▄· 
       ·██ ▐███▪▀▄.▀·▐█ ▀ ▪▐█ ▀█ 
       ▐█ ▌▐▌▐█·▐▀▀▪▄▄█ ▀█▄▄█▀▀█ 
       ██ ██▌▐█▌▐█▄▄▌▐█▄▪▐█▐█ ▪▐▌
       ▀▀  █▪▀▀▀ ▀▀▀ ·▀▀▀▀  ▀  ▀ 
 █████   █████ █████ ███████████  █████████ 
░░███   ░░███ ░░███ ░█░░░███░░░█ ███░░░░░███
 ░███    ░███  ░███ ░   ░███  ░ ░███    ░░░ 
 ░███████████  ░███     ░███    ░░█████████ 
 ░███░░░░░███  ░███     ░███     ░░░░░░░░███
 ░███    ░███  ░███     ░███     ███    ░███
 █████   █████ █████    █████   ░░█████████ 
░░░░░   ░░░░░ ░░░░░    ░░░░░     ░░░░░░░░░  
      ,----,     ,----..        ,---,     ,---, 
    .'   .' \   /   /   \    ,`--.' |  ,`--.' | 
  ,----,'    | /   .     :  /    /  : /    /  : 
  |    :  .  ;.   /   ;.  \:    |.' ':    |.' ' 
  ;    |.'  /.   ;   /  ` ;`----':  |`----':  | 
  `----'/  ; ;   |  ; \ ; |   '   ' ;   '   ' ; 
    /  ;  /  |   :  | ; | '   |   | |   |   | | 
   ;  /  /-, .   |  ' ' ' :   '   : ;   '   : ; 
  /  /  /.`| '   ;  \; /  |   |   | '   |   | ' 
./__;      :  \   \  ',  /    '   : |   '   : | 
|   :    .'    ;   :    /     ;   |.'   ;   |.' 
;   | .'        \   \ .'      '---'     '---'   
`---'            `---`                          
```

Extended Play of canonical 2011 & popular Dollchan BYTEBEAT greatest hits on-a-chip:
- **Tiny Tapeout (`MegaBytebeatTT`)**: frozen at Tracks `0..4` (`MegaBytebeat<5, 2, true, true>`, with PR #98 per-formula 16-entry LUTs on Tracks 0, 1, 3).
- **ISHI-KAI (`MegaBytebeatIshikai16`)**: all 16 tracks (`0..15`) on 8 simultaneous 8-bit R-2R DACs with a 1-bit A/B-side selector (`MegaBytebeat<16, 8, false, false>`, Side A = Tracks `0..7`, Side B = Tracks `8..15`, PR #98 LUTs on Tracks 0, 1, 3).

| Track | ID | Title | Artist (Year) | Category | Default (`{d,c,b,a}`) |
| :---: | :--- | :--- | :--- | :--- | :---: |
| `0` | `the42melody` | the 42 melody | people on irc (2011) | TT + ISHI-KAI (LUT) | `0x0a2a` |
| `1` | `fractaltrees` | fractal trees | danharaj (2011) | TT + ISHI-KAI (LUT) | `0x0a0f` |
| `2` | `untitleddroid` | untitled | droid (2011) | TT + ISHI-KAI | `0x4516` |
| `3` | `atunetoshare` | a tune to share | Niklas_Roy (2011) | TT + ISHI-KAI (LUT) | `0x00d9` |
| `4` | `sierpinskiharmony` | sierpinski harmony | miiro / viznut (2011) | TT + ISHI-KAI | `0xa375` |
| `5` | `viznut_orig` | Algorithmic Symphony #1 | viznut (2011) | ISHI-KAI Canonical 2011 | `0xf48c` |
| `6` | `lost_in_space` | Lost in Space | xpansive (2011) | ISHI-KAI Canonical 2011 | `0xbd98` |
| `7` | `viznut_melody` | Another Attempt at Melody Construction | viznut (2011) | ISHI-KAI Canonical 2011 | `0xe4a2` |
| `8` | `rrrola_ca98` | CA98 Packed-Hex Sequencer | rrrola / ryg (2011) | ISHI-KAI Canonical 2011 | `0xca98` |
| `9` | `street_surfer` | Street Surfer | skurk, raer (2011) | ISHI-KAI Canonical 2011 | `0x2384` |
| `10` | `viznut_xpansive_varjo` | Combined xpansive + varjohukka | viznut (2011) | ISHI-KAI Canonical 2011 | `0x9d67` |
| `11` | `stimmer_melody` | Stimmer's Melody | stimmer (2011) | ISHI-KAI Canonical 2011 | `0x39bd` |
| `12` | `crowd` | Crowd | kragen / erlehmann (2011) | ISHI-KAI Canonical 2011 | `0xb4c7` |
| `13` | `neurofunk` | Neurofunk | SthephanShi (2022) | ISHI-KAI Dollchan R=2 | `0x3af6` |
| `14` | `aliens_encounter_drums` | Aliens Encounter + Drums | SthephanShi (2017) | ISHI-KAI Dollchan R=2 | `0x9845` |
| `15` | `child_swings` | Child Swings | SthephanShi (2017) | ISHI-KAI Dollchan R=2 | `0x5599` |

