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
| Servo SG90 „360°” (brațe) | 2 | se leagănă cât țineți R3; cu SG90 de 180° puneți `SERVO_360 0` |
| LED roșu 5 mm + rezistor 330 Ω (ochi) | 2 + 2 | |
| Difuzor 8 Ω 0,5 W (în gura ursului) + 2 rezistoare 330 Ω în paralel | 1 + 2 | `SUNET 2` |
| HC-SR04 în piept | 1 | nu lasă ursul să se lovească de laptop sau de perete |
| *Opțional:* HC-SR04 cu fața în jos | 3 | marginea mesei (`USE_MARGINI 1`) |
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
| PWM1 / PWM2 | – | servo brațul (laba) stâng / drept: portocaliu sus (semnal), roșu la mijloc (+5V), maro jos (GND) |
| PWM4 / PWM5 | – | LED ochi stâng / drept (piciorul lung prin 330 Ω la semnal, cel scurt la GND) |
| Rândul de jos, găurile 9 / 8 | D9 / D8 | HC-SR04 în piept: TRIG / ECHO |
| Rândul de jos, găurile 3 / 2 | D3 / D2 | *opțional:* HC-SR04 în jos, față-stânga |
| Rândul de jos, găurile 5 / 4 | D5 / D4 | *opțional:* HC-SR04 în jos, față-dreapta |
| Rândul de jos, găurile 7 / 6 | D7 / D6 | *opțional:* HC-SR04 în jos, spate |
| Servo 7: pinul din mijloc (+5V) / de jos (GND) | 5V / GND | HC-SR04 din piept: VCC / GND (cu toți cei 4 senzori: printr-un breadboard) |
| D10–D13 | – | receptorul PS2 (din kit); nu legați nimic în găurile 0, 1, 10–13 |

## Brațele (2 × SG90 „360°”)

Cât țineți apăsat **R3** (apăsați stickul drept), brațele se leagănă: **stângul puțin în spate și dreptul puțin în față, în același timp**, apoi amândouă înapoi la locul lor, și tot așa (de ~2,5 ori pe secundă). Când dați drumul, se opresc **la locul lor**. L3 nu mișcă brațele. Altfel brațele stau pe loc (și în dans, la înviere și la moarte), ca să nu se lovească de nimic.

„Dus” și „întors” au exact același număr de impulsuri de servo (20 ms): așa bețele revin unde au fost. Bățul stâng merge puțin mai încet (`BRAT_VITEZA_L 40`), dreptul cu viteza maximă (50).

1. **Cablurile:** bățul stâng (al ursului, privit din spate) la coloana **PWM1**, dreptul la **PWM2**: portocaliu sus, roșu la mijloc, maro jos. Acumulatorul trebuie pornit (servo-urile iau curent de la el).
2. **Probă:** țineți R3. Stângul trebuie să plece în spate, dreptul în față. Dacă stângul pleacă în față: `BRAT_INVERS_L = true`; dacă dreptul pleacă în spate: `BRAT_INVERS_R = true`.
3. **Viteza:** `BRAT_VITEZA_L` / `_R` (50 = maxim). Mai mic = mai încet și mai puțin. **Dacă un băț începe să fugă încet într-o parte** (nu mai revine la loc), viteza lui e prea mică pentru servo-ul vostru: măriți-o înapoi (spre 50). Dacă vreți totuși viteza mică, încercați `BRAT_MIJLOC_L` (sau `_R`) = 92; dacă fuge mai tare, 88.

## Configurare (începutul fișierului `R0b0_D0ba.ino`)

| Setare | Implicit | Ce face |
| --- | --- | --- |
| `USE_LAPTOP` | 1 | primește bătăile de la pagina de pe laptop, pe USB |
| `MIC_ROBOT` | 0 | 1 = ascultă și microfonul de pe robot (A0) |
| `MIC_METODA` | 2 | microfonul de pe robot: 2 = energie pe 20 ms, 1 = vârf |
| `SUNET` | 2 | 2 = sunete generate de Arduino pe difuzor; 3 = ISD1820; 1 = DFPlayer; 0 = fără |
| `SERVO_360` | 1 | 1 = brațe cu servo de 360° (rotație continuă); 0 = SG90 de 180° |
| `USE_MARGINI` | 0 | 1 = senzorii de margine (doar după ce trec `TEST_SENZORI`) |
| `USE_US_FATA` | 1 | ultrasonicul din piept: cu un obiect la sub 20 cm în față (`OBSTACOL_CM`), ursul nu mai merge înainte; vede doar până la 40 cm (`US_FATA_MAX_CM`) |
| `BRAT_PULS` | 1 | cât de departe se leagănă brațele (impulsuri de 20 ms; 1 = cel mai puțin) |
| `BRAT_VITEZA_L` / `_R` | 40 / 50 | viteza fiecărui băț (50 = maxim); prea mică = bățul fuge într-o parte |
| `BRAT_MIJLOC_L` / `_R` | 90 | „stai”-ul fiecărui servo; schimbați doar dacă bățul fuge (92 sau 88) |
| `BRAT_PAUZA_MS` | 200 | cât stau brațele între „dus” și „întors” |
| `BRAT_INVERS_L` / `_R` | false | true dacă stângul pleacă în față / dreptul pleacă în spate |
| `TEST_ROTI`, `TEST_SENZORI`, `TEST_BUTOANE`, `DEBUG_MIC` | 0 | teste, câte unul pe rând |

## Instalare și pornire

1. Instalați [Arduino IDE](https://www.arduino.cc/en/software). Deschideți `firmware/R0b0_D0ba/R0b0_D0ba.ino` (bibliotecile sunt deja în folder), alegeți *Arduino Uno* și portul, apoi *Upload*.
2. **Închideți Serial Monitor și Serial Plotter** din Arduino IDE (altfel portul USB e ocupat).
3. Deschideți `web/urechea_digitala.html` în Chrome sau Edge.
4. **Conectează ursul** → alegeți portul plăcii (de obicei „USB-SERIAL CH340”). Placa repornește o dată.
5. **Pornește microfonul** → permiteți accesul.
6. Porniți maneta (ochii clipesc de 2 ori când e găsită). Bateți toba: un ropot îl trezește, apoi fiecare lovitură e un pas de dans.
7. Reglați sensibilitatea din pagină: bara galbenă trebuie să treacă de linia roșie doar la loviturile de tobă.

La prima montare: `TEST_ROTI 1` (fiecare motor pe rând; completați `MOTOR_FATA_STANGA` … și `INVERS_M1` …), apoi calibrarea turului: cu ursul adormit, țineți apăsat R2 și dați drumul la tur complet (se salvează în EEPROM).

## Maneta PS2 (ursarul)

| Buton | Acțiune |
| --- | --- |
| Săgeți, L1 / R1 | condus manual (pornire lină) |
| □ sau △ | o bătaie de tobă din manetă |
| START | trezește ursul |
| ✕ | treaz: moartea ursului; adormit: oprește sunetul |
| ○ | treaz: salutul; adormit: următoarea poveste (doar cu DFPlayer) |
| SELECT | ascultarea tobei pornită / oprită (laptop și microfon) |
| R3 (apăsați stickul drept) ținut | brațele se leagănă (stângul în spate, dreptul în față); la eliberare se opresc la loc |
| L2 | senzorul din piept oprit (vibrație lungă) / pornit (vibrație scurtă) |
| R2 ținut apăsat (ursul doarme) | calibrarea turului de la înviere |

Maneta vibrează scurt la fiecare bătaie primită și la fiecare pornire a plăcii.

## Siguranță

Senzorul din piept e activ implicit. Când un obiect (laptopul, un perete, o mână) e la mai puțin de 20 cm în fața pieptului, **ursul nu mai poate merge înainte**, nici din manetă, nici din dans; se oprește pe la 15–18 cm. Toate celelalte mișcări (înapoi, lateral, rotire) rămân permise. Ursul nu se retrage singur; dacă ursarul insistă să meargă înainte, mârâie și maneta vibrează scurt (cel mult o dată la 3 s). Când obstacolul dispare, ursul pornește singur, cu butonul ținut în continuare. Cât merg motoarele, senzorul e bruiat (vede ceva la câțiva cm, chiar și cu roțile ținute pe loc). Bruiajul însă doar scurtează citirile, nu le lungește, așa că **din mers** „liber” se crede pe loc, iar „aproape” e doar suspect: se măsoară din nou cu roțile oprite o clipă (~8 ms, nu se simte), la 25 ms. Abia când **3 astfel de citiri la rând se potrivesc** (același obiect), ursul se oprește; bruiajul sare aiurea și e ignorat, așa că mersul înainte rămâne **lin**. Imediat după ce se oprește, ursul se mai leagănă și senzorul vede podeaua la 5–10 cm: în primele 0,7 s după oprire contează doar ce se potrivește cu obstacolul văzut din mers. Se deblochează doar când vede de 3 ori la rând drum liber. Citirile sub 5 cm sunt vibrații, nu obstacole (o palmă lipită de senzor nu mai contează). În timpul măsurării difuzorul tace o clipă, pentru că și el bruiază când mârâie; cât vibrează maneta, senzorul nu măsoară (receiverul bruiază atunci). Senzorul vede doar până la 40 cm (tavanul și ce e mai departe = drum liber), iar obstacolul trebuie confirmat de 3 citiri curate la rând care se potrivesc. Măsurarea se face fără `pulseIn`, așa că merge și cu clonele HC-SR04 care pornesc ecoul târziu sau rămân „agățate”. Dacă senzorul nu mai răspunde 1,5 s, ursul nu rămâne blocat. **L2** pe manetă oprește / pornește senzorul. Pe pagina `urechea_digitala.html` (sau în Serial Monitor, 115200) apare de 3 ori pe secundă ce vede senzorul, de ex. `piept: 15 cm - BLOCAT inainte`, `piept: nimic pana la 40 cm - liber (vibratii ignorate: 12)` sau `piept: NU RASPUNDE - ...` cu cauza. Testați pe podea, nu cu ursul ridicat: în aer roțile se învârt libere și vibrează mult mai mult. Laptopul stă în fața ursului, la ~50 cm.


| Pericol | Senzor | Ce face robotul |
| --- | --- | --- |
| Marginea mesei (opțional) | 3 HC-SR04 cu fața în jos | frânează în ~30 ms, se retrage 0,3 s, blochează direcția 1,5 s |
| Obiect la sub 20 cm în față | HC-SR04 în piept | se oprește și nu mai merge înainte; înapoi, lateral și rotirea merg în continuare |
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
| Nu vrea să meargă înainte | senzorul din piept vede ceva la sub 20 cm (masa, costumul, laptopul prea aproape): ridicați-l, puneți-l drept, decupați costumul în fața lui |
| Ursul nu se mișcă deloc | apăsați L2: dacă acum merge, senzorul din piept îl ținea blocat (citiți „Senzor piept” pe pagină). Dacă nici înapoi / rotire nu merg, problema nu e senzorul: maneta (ochii clipesc de 2 ori la pornire?) sau acumulatorul |
| Se oprește aiurea, fără obstacol | dacă se oprește des fără obstacol: înclinați senzorul puțin în sus (~10°), ca fasciculul să nu atingă podeaua, și prindeți-l pe burete / bandă dublu adezivă groasă (vibrațiile). Dacă rămâne blocat fără obstacol: verificați TRIG pe 9 și ECHO pe 8 (bine înfipte); alimentați senzorul din VCC-ul header-ului Ultrasonic (5 V de la Arduino); prindeți senzorul pe o bucată de burete sau bandă dublu adezivă groasă (să nu-i ajungă vibrațiile de la motoare); două tuburi scurte de hârtie pe „ochi” îngustează raza |
| Se apropie totuși de laptop | citiți „Senzor piept” pe pagină. `NU RASPUNDE` = urmați cauza scrisă acolo (fir TRIG/ECHO/VCC/GND). Scrie „nimic” deși laptopul e în față = senzorul bate pe ecranul înclinat și ecoul pleacă în sus: coborâți senzorul sau îndreptați-l spre marginea din față a laptopului |
| Pagina scrie `NU RASPUNDE - ECHO nu porneste` | senzorul nu primește TRIG sau curent: TRIG în gaura 9, VCC și GND bine înfipte, acumulatorul pornit |
| Pagina scrie `NU RASPUNDE - ECHO sta mereu sus` sau `ECHO da zgomot` | firul ECHO nu face contact în gaura 8 sau TRIG/ECHO sunt inversate |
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
