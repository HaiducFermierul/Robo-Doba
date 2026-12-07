# R0b0 D0ba – ursul robotic din „Jocul Ursului”

**Un urs robotic care reconstituie ritualul de Anul Nou din Bucovina și Moldova: dansează pe o tobă reală, „moare” când toba tace și „învie” la ropotul publicului.** Numele vine de la *dobă*, cuvântul popular pentru tobă.

Proiect pentru concursul de hardware și programare cu tema *„Patrimoniu cultural și tehnologii digitale avansate”*: un companion robotic care aduce patrimoniul cultural mai aproape de oameni.

> *English summary:* R0b0 D0ba is a robotic bear that re-enacts the Romanian New Year “Bear Dance” from Bukovina and Moldavia. A laptop listens to a real drum through its microphone (a browser page using Web Audio) and sends every beat to the robot over USB (Web Serial). The bear dances on every beat, “dies” when the drum stops and comes back to life only when the audience plays a drum roll – the death-and-rebirth cycle of the original ritual. Arduino UNO, 4WD mecanum chassis, PS2 controller.

---

## Ideea

În ajunul Anului Nou, cetele din Moldova și Bucovina umblă cu Ursul: un flăcău îmbrăcat în blană dansează după tobe, cade „mort” și este readus la viață de ursar. Ritualul simbolizează moartea și renașterea naturii și trecerea dintre ani.

R0b0 D0ba nu dansează pe o melodie înregistrată. **Ascultă o tobă adevărată.** Vizitatorul nu privește tradiția, ci o execută: el devine toboșarul cetei, iar ursul trăiește doar cât bate toba.

- **Utilizatori:** copii (școli, ateliere de muzeu), turiști, diaspora care nu prinde obiceiul de 31 decembrie.
- **Context:** muzee și festivaluri de datini de iarnă din Bucovina.
- **Tehnologie:** detecția loviturilor de tobă în timp real (Web Audio), legătură browser–robot pe USB (Web Serial), coregrafie omnidirecțională pe roți mecanum, pașii dansului codificați ca „partitură digitală”.

## Cum funcționează

```mermaid
stateDiagram-v2
    direction LR
    state "Hibernează" as Hib
    state "Învierea" as Invierea
    state "Treaz / joacă pe tobă" as Joaca
    state "Moartea ursului" as Moartea
    state "Mort" as Mort
    [*] --> Hib
    Hib --> Invierea: ropot (5 bătăi rapide) sau START
    Invierea --> Joaca: după un tur complet
    Joaca --> Joaca: fiecare bătaie = stânga-dreapta pe loc
    Joaca --> Moartea: după dans, toba tace 5 s (sau ✕)
    Moartea --> Mort: după ≈ 3 s
    Mort --> Invierea: ropot sau START
```

- **Hibernează** (la pornire): ochii „respiră” încet și, din 20 în 20 de secunde, sforăie.
- **Învierea:** ochii se aprind, mormăie, ridică labele și face un singur tur complet, lent, pe loc.
- **Joacă pe tobă:** la fiecare bătaie se mișcă rapid stânga-dreapta, pe loc, și mișcă labele. Toba mai rapidă înseamnă dans mai iute.
- **Moartea ursului:** doar după ce a dansat (minimum 4 bătăi), dacă toba tace 5 secunde. Se clatină încet, lasă capul, ochii se sting. Rămâne „mort” până la un nou ropot.

```mermaid
flowchart LR
    T["Toba"] --> M["Microfonul laptopului"]
    M --> P["urechea_digitala.html<br/>Chrome / Edge"]
    P -- "'B' pe USB" --> A["Arduino UNO"]
    PS2["Maneta PS2<br/>(ursarul)"] --> A
    A --> R["Roți mecanum"]
    A --> S["Servo cap și labe"]
    A --> O["Ochi LED, difuzor"]
```

## Urechea digitală

Pagina [`web/urechea_digitala.html`](web/urechea_digitala.html) rulează local, în Chrome sau Edge, fără instalare și fără internet:

| Etapă | Ce face |
| --- | --- |
| Microfon | Web Audio, fără anulare de ecou, reducere de zgomot sau control automat al volumului |
| Nivel | vârful semnalului în bucăți de 512 eșantioane (~11 ms) |
| Zgomot de fond | coboară repede, urcă încet, deci se adaptează la sală |
| Lovitură | nivelul trece de prag **și** e de 1,8 ori peste media ultimelor ~130 ms; minimum 150 ms între lovituri |
| Sensibilitate | cursor 1–10; graficul arată nivelul (galben) și pragul (roșu) |
| Trimitere | litera `B` pe portul serial (Web Serial, 115200 baud) |
| Rezervă | tasta **Spațiu** trimite o bătaie manuală |

Pe Arduino, fiecare `B` primit e tratat exact ca o bătaie auzită (ropotul trezește ursul, fiecare bătaie e un pas de dans, liniștea îl „omoară”).

**Microfonul de pe robot (opțional).** Cu `MIC_ROBOT 1`, robotul ascultă și un senzor de sunet legat pe A0, cu detecție pe energia semnalului în ferestre de 20 ms. Modulul KY-037 testat de noi a dat un semnal prea slab de la 1 m, de aceea varianta implicită folosește laptopul. Pentru un microfon pe robot recomandăm un modul cu amplificator (MAX4466).

## Hardware

| Componentă | Buc. | Observații |
| --- | --- | --- |
| Kit 4WD mecanum: Arduino UNO, QGPMaker MotorShield V5.5a, 4 motoare GM37-520, maneta PS2 | 1 | din kitul concursului |
| Acumulator LiPo 3S 11,1 V 4000 mAh (XT60) | 1 | din kit; se încarcă **doar** cu încărcător LiPo cu balansare |
| Laptop cu Chrome sau Edge + cablu USB A–B | 1 | ascultă toba și ține placa alimentată stabil |
| Servo SG90 „360°” (cap, labe) | 2–3 | cu SG90 de 180° puneți `SERVO_360 0` |
| LED roșu 5 mm + rezistor 330 Ω (ochi) | 2 + 2 | |
| Difuzor 8 Ω 0,5 W (în gura ursului) + 2 rezistoare 330 Ω în paralel | 1 + 2 | `SUNET 2` |
| *Opțional:* HC-SR04 (1 în piept, 3 cu fața în jos) | 4 | siguranță la margine și perete |
| *Opțional:* senzor de sunet pe A0 (MAX4466 recomandat) | 1 | `MIC_ROBOT 1` |
| Fire Dupont, breadboard mic, bandă izolatoare | – | |
| Costum: pătură sau pluș maro, carton, ciucuri roșii | – | din casă |

## Cablaj

Placa: QGPMaker MotorShield V5.5a (pe placă scrie „Pi V5.5a”). Encoderele motoarelor **nu se folosesc**: scoateți-le cablurile (mufele albe mici cu 4 fire), pentru că ocupă pinii D2–D9.

| Unde pe shield | Pin UNO | Conectat la |
| --- | --- | --- |
| Header Ultrasonic, pinul ECHO | A1 | difuzorul, prin 2 rezistoare de 330 Ω în paralel; celălalt fir la GND |
| Header Ultrasonic, pinul TRIG | A0 | *opțional:* senzor de sunet AO |
| Header Ultrasonic, VCC / GND | 5V / GND | *opțional:* senzor de sunet VCC / GND |
| PWM0 | – | servo cap |
| PWM1 / PWM2 | – | servo laba stângă / dreaptă |
| PWM4 / PWM5 | – | LED ochi stâng / drept (piciorul lung prin 330 Ω la semnal, cel scurt la GND) |
| Rândul de jos, găurile 9 / 8 | D9 / D8 | *opțional:* HC-SR04 în piept: TRIG / ECHO |
| Rândul de jos, găurile 3 / 2 | D3 / D2 | *opțional:* HC-SR04 în jos, față-stânga |
| Rândul de jos, găurile 5 / 4 | D5 / D4 | *opțional:* HC-SR04 în jos, față-dreapta |
| Rândul de jos, găurile 7 / 6 | D7 / D6 | *opțional:* HC-SR04 în jos, spate |
| Servo 7: pinul din mijloc (+5V) / de jos (GND) | 5V / GND | breadboard: VCC și GND pentru HC-SR04 |
| D10–D13 | – | receptorul PS2 (din kit); nu legați nimic în găurile 0, 1, 10–13 |

## Configurare (începutul fișierului `R0b0_D0ba.ino`)

| Setare | Implicit | Ce face |
| --- | --- | --- |
| `USE_LAPTOP` | 1 | primește bătăile de la pagina de pe laptop, pe USB |
| `MIC_ROBOT` | 0 | 1 = ascultă și microfonul de pe robot (A0) |
| `MIC_METODA` | 2 | microfonul de pe robot: 2 = energie pe 20 ms, 1 = vârf |
| `SUNET` | 2 | 2 = sunete generate de Arduino pe difuzor; 3 = ISD1820; 1 = DFPlayer; 0 = fără |
| `SERVO_360` | 1 | 1 = servo cu rotație continuă (labele „flutură”); 0 = SG90 de 180° |
| `USE_MARGINI` | 0 | 1 = senzorii de margine (doar după ce trec `TEST_SENZORI`) |
| `USE_US_FATA` | 0 | 1 = ultrasonicul din piept (perete, salutul vizitatorilor) |
| `TEST_ROTI`, `TEST_SENZORI`, `TEST_BUTOANE`, `DEBUG_MIC` | 0 | teste, câte unul pe rând |

## Instalare și pornire

1. Instalați [Arduino IDE](https://www.arduino.cc/en/software). Deschideți `firmware/R0b0_D0ba/R0b0_D0ba.ino` (bibliotecile sunt deja în folder), alegeți *Arduino Uno* și portul, apoi *Upload*.
2. **Închideți Serial Monitor și Serial Plotter** din Arduino IDE (altfel portul USB e ocupat).
3. Deschideți `web/urechea_digitala.html` în Chrome sau Edge.
4. **Conectează ursul** → alegeți portul plăcii (de obicei „USB-SERIAL CH340”). Placa repornește o dată.
5. **Pornește microfonul** → permiteți accesul.
6. Porniți maneta (ochii clipesc de 2 ori când e găsită). Bateți toba: un ropot îl trezește, apoi fiecare lovitură e un pas de dans.
7. Reglați sensibilitatea din pagină: bara galbenă trebuie să treacă de linia roșie doar la loviturile de tobă.

La prima montare: `TEST_ROTI 1` (fiecare motor pe rând; completați `MOTOR_FATA_STANGA` … și `INVERS_M1` …), apoi calibrarea turului: cu ursul adormit, țineți apăsat R3 și dați drumul la tur complet (se salvează în EEPROM).

## Maneta PS2 (ursarul)

| Buton | Acțiune |
| --- | --- |
| Săgeți, L1 / R1 | condus manual (pornire lină) |
| □ sau △ | o bătaie de tobă din manetă |
| START | trezește ursul |
| ✕ | treaz: moartea ursului; adormit: oprește sunetul |
| ○ | treaz: salutul; adormit: următoarea poveste (doar cu DFPlayer) |
| SELECT | ascultarea tobei pornită / oprită (laptop și microfon) |
| R2 / L2 | sensibilitatea microfonului de pe robot (se ține minte) |
| R3 ținut apăsat | calibrarea turului de la înviere |

Maneta vibrează scurt la fiecare bătaie primită și la fiecare pornire a plăcii.

## Siguranță (cu senzorii montați)

| Pericol | Senzor | Ce face robotul |
| --- | --- | --- |
| Marginea mesei | 3 HC-SR04 cu fața în jos | frânează în ~30 ms, se retrage 0,3 s, blochează direcția 1,5 s |
| Perete în față | HC-SR04 în piept | nu merge mai aproape de 25 cm |
| E ridicat de pe masă | senzorii de margine | roțile se opresc |
| Un senzor se deconectează | fără ecou = „margine” | direcția lui se blochează |

## Sunete

**`SUNET 2` (implicit):** Arduino generează pe difuzor mormăitul, salutul, mârâitul de avertizare, moartea și sforăitul. Poveștile din [`docs/povesti.md`](docs/povesti.md) se redau de pe telefon. Variantele cu modul ISD1820 (`SUNET 3`) și DFPlayer Mini (`SUNET 1`) sunt descrise în comentariile din cod și în `docs/povesti.md`.

## Alimentare

- Acumulatorul LiPo 3S: plin = 12,6 V; nu-l folosiți sub ~10,5 V în repaus. Se încarcă **doar** cu încărcător LiPo cu balansare (mufa albă cu 4 pini). Scoateți mufa XT60 când robotul nu e folosit.
- Țineți cablul USB legat la laptop: pe lângă bătăi, ține logica plăcii alimentată stabil când pornesc motoarele.

## Probleme frecvente

| Simptom | Rezolvare |
| --- | --- |
| Pagina nu se conectează | închideți Serial Monitor / Serial Plotter; folosiți Chrome sau Edge |
| Pagina numără bătăi, ursul nu reacționează | verificați „Ursul: conectat”; după START așteptați să termine turul; SELECT poate opri ascultarea |
| Bătăi false când se vorbește | scădeți sensibilitatea; țineți laptopul lângă tobă, departe de cel care vorbește |
| Ursul se oprește după câțiva cm | `USE_MARGINI 1` fără senzori montați: puneți `0` |
| Merge doar cu USB legat | lăsați USB-ul legat (alimentarea logicii); verificați acumulatorul |
| Ochii clipesc de 6 ori | maneta nu e pornită; robotul o caută singur în fiecare secundă |

## Structura

```
firmware/R0b0_D0ba/        codul pentru Arduino UNO (+ bibliotecile kitului)
web/urechea_digitala.html  pagina care ascultă toba și trimite bătăile pe USB
tools/Test_Microfon/       test pentru un senzor de sunet pe A0
docs/povesti.md            poveștile ursului și sursele sunetelor
media/                     poze și demo
```

## Context cultural și surse

- [Când se merge cu Ursul – semnificația obiceiului (Știrile ProTV)](https://stirileprotv.ro/divers/cand-se-merge-cu-ursul.html)
- [Romania's bear dancers (Culture Trip)](https://theculturetrip.com/romania/articles/romanias-bear-dancers-where-villagers-don-animal-hides-in-ritual)
- [Ursul și ursarul în jocurile rituale din Moldova (Diacronia)](https://www.diacronia.ro/indexing/details/A31288/pdf)
- [Urși, capre și măști tradiționale la Suceava (Observator)](https://observatornews.ro/social/strazile-din-suceava-au-explodat-in-culoare-ursi-capre-si-masti-traditionale-au-cucerit-orasul-641347.html)

## Echipa

<!-- De completat înainte de commit: numele membrilor echipei. -->
- Nume Prenume – mecanică și costum
- Nume Prenume – electronică și cod
- Nume Prenume – sunet și prezentare

## Licență

Codul este publicat sub [GPL-3.0](LICENSE), pentru că include biblioteca `PS2X_lib` (Bill Porter, GPL-3.0; modificată aici pentru citiri care nu blochează programul). `Adafruit_MS_PWMServoDriver` are licență BSD (Adafruit Industries); fișierele `QGPMaker_MotorShield` provin de la producătorul kitului ([7gp.cn](https://www.7gp.cn/archives/308)). Sunetele folosite și licențele lor sunt trecute în [`docs/povesti.md`](docs/povesti.md).
