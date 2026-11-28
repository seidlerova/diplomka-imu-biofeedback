# Hodnocení posturální stability pomocí inerciálních senzorů M5StickC Plus2

Souběh firmwaru a webové aplikace pro měření a vyhodnocení stoje na jedné nebo
více nohou: senzory **M5StickC Plus2** (MEMS **MPU6886**) vzorkují náklon trupu
na **50 Hz** a posílají ho CSV linkou přes USB, webová aplikace ho přijme,
zobrazí jako **vizuální biofeedback** a spočítá **šest skupin posturálních
statistik** včetně **laterální preference** („na které polovině těla stojím“).

Repozitář: <https://github.com/seidlerova/diplomka-imu-biofeedback>

---

## Obsah

1. [Účel a struktura repozitáře](#1-účel-a-struktura-repozitáře)
2. [Architektura systému](#2-architektura-systému)
3. [Hardware](#3-hardware)
4. [Firmware `imu_stream.ino`](#4-firmware-imu_streamino)
5. [Komunikační protokol](#5-komunikační-protokol)
6. [Webová aplikace `index.html`](#6-webová-aplikace-indexhtml)
7. [Definice a vzorce statistik](#7-definice-a-vzorce-statistik)
8. [Exportní formáty](#8-exportní-formáty)
9. [Reprodukovatelné sestavení a ověření](#9-reprodukovatelné-sestavení-a-ověření)
10. [Známá omezení](#10-známá-omezení)
11. [Citace](#11-citace)

---

## 1. Účel a struktura repozitáře

Řešení tvoří přesně tři soubory, aby šlo řešení zopakovat i na cizím počítači:

| Soubor | Role | Rozsah |
|---|---|---|
| [`firmware/imu_stream.ino`](firmware/imu_stream.ino) | Arduino sketch pro M5StickC Plus2 – 50 Hz vzorkování, komplementární filtr, CSV výstup, stav na TFT | C++ / Arduino |
| [`webapp/index.html`](webapp/index.html) | Webová aplikace – Web Serial příjem, simulátor, biofeedback, statistiky, export | jeden HTML soubor, vanilla JS, bez buildu a bez internetového připojení |
| `README.md` | tato dokumentace | – |

Všechny výpočty, které ovlivňují výsledek měření (filtrace, mapování os,
statistiky), jsou popsány v této dokumentaci a současně implementovány tak,
aby definice a kód byly jedna a táž věc: skupiny statistik v sekci
[7](#7-definice-a-vzorce-statistik) odpovídají registru `STAT_GROUPS`
a funkci `computeStats()` v `webapp/index.html` jeden ku jednomu.

---

## 2. Architektura systému

```
 ┌───────────────────────────┐   USB (USB-C)   ┌──────────────────────────────────────┐
 │ M5StickC Plus2  #1        │   UART0,        │  Webová aplikace (Chrome / Edge)     │
 │  MPU6886 ──► komplement.  │   115200 Bd     │                                      │
 │  filtr ──► roll, pitch    │────────┐        │  ┌────────────┐  ┌─────────────────┐  │
 │  TFT: stav, FS, R/P       │        │        │  │ Web Serial │  │  Simulátor      │  │
 └───────────────────────────┘        │        │  │ (N portů)  │  │ 2 virt. senzory │  │
 ┌───────────────────────────┐        │        │  └─────┬──────┘  └────────┬────────┘  │
 │ M5StickC Plus2  #2 … #N   │────────┤        │        └────────┬─────────┘           │
 └───────────────────────────┘        │        │                 ▼                     │
                               CSV + #meta    │        ingestLine() / feedChunk()      │
                                              │                 ▼                     │
                                              │   mapování na osy těla (ML, AP)        │
                                              │   + ofset nulového středu              │
                                              │                 ▼                     │
                                              │   SampleStore (200 000 vzorků/senzor)  │
                                              │        │              │               │
                                              │        ▼              ▼               │
                                              │  biofeedback     computeStats()        │
                                              │  (terč, stopa,   (6 skupin, 250 ms)    │
                                              │   grafy, L/R)          │               │
                                              │                        ▼               │
                                              │        tabulka · CSV · JSON export     │
                                              └──────────────────────────────────────┘
```

**Kde se co počítá a proč**

* **Firmware** zná pouze osy senzoru. Spočítá dvě složky náklonu vztažené
  k referenční poloze změřené při kalibraci a pošle je bez jakéhokoli
  anatomického mapování. Díky tomu je tentýž firmware použitelný i pro jiné
  než dorzální snímání (loket, lýtko, referenční senzor na hrudi) a na těle
  se nemusí řešit, kterým směrem zrovna „dívá“.
* **Webová aplikace** je jediné místo, kde se rozhoduje, která složka je
  mediolaterální (ML) a která anteroposteriorní (AP), jaké jsou znaménka
  a kde je nulový střed. Rozhodnutí jsou uživatelsky přístupná, viditelná
  v kartě každého senzoru a součástí exportu, takže je lze u každého měření
  zpětně zkontrolovat.
* **Statistiky** se počítají z celé délky záznamu, ne z klouzavého okna,
  aby jejich hodnota nezávisela na tom, v kterou chvíli se právě kreslí
  obrazovka. Pro plynulost se překreslují nejvýše 4× za sekundu (viz
  [6.7](#67-nastavení-vyhodnocování-a-tabulka-statistik)).

---

## 3. Hardware

### 3.1 M5StickC Plus2

| Vlastnost | Hodnota | Význam pro měření |
|---|---|---|
| MEMS senzor | InvenSense **MPU6886**, 6 os (3× akcelerometr, 3× gyroskop) | zdroj dat |
| Připojení senzoru | interní I2C sběrnice, adresa `0x68` | firmware ji nenastavuje – bere ji z knihovny |
| MCU | dvoujádrový ESP32 (Xtensa LX6) | časování, filtrace, USB výstup |
| Displej | 1,14", 135 × 240 px, M5GFX | stav streamu, skutečná FS, živé Roll/Pitch |
| Tlačítko M5 | GPIO 37 | kalibrace nuly (krátký stisk), pauza (dlouhý stisk) |
| Sériová linka | UART0 přes vestavěný USB–UART most, `Serial` | CSV proud, 115200 Bd |

Firmware pracuje s výchozími rozsahemi, které nastavuje knihovna
(`M5.Imu.begin()`), a mění pouze to, co musí: osovou mapu, filtr a výstup.
Rozsahy proto ověřte zápisem `#BIAS` a hodnotami `ax…az` v klidu
(`|a| ≈ 1 g`).

> **Ovladač USB–UART mostu.** Plus2 se v různých revizích dodává s různým
> mostem. Pokud se port v správci zařízení neobjeví, nainstalujte ovladač,
> který nabízí M5Burner / M5Stack dokumentace – firmware s tím nic nedělá.

### 3.2 Osy senzoru a uchycení

Knihovna udává osy tak, jak je má čip: osy `X`, `Y`, `Z` na těle senzoru.
Při kalibraci firmware změří, **která osa zrovna splývá s tížnicí**, a tu
ze tří os pro výstup vynechá – kolem vlastní osy tížnice není náklon z
akcelerometru měřitelný (viz [4.3.1](#431-proč-dvě-složky-ne-tři)). Zjištěná
osa se hlásí v řádku `#ZERO` / `#INFO` jako `gravity_axis` a v tabulce
[4.3.5](#435-mapa-výstupních-kanálů) je pravidlo, které složky se pak dostanou
do sloupců `roll` a `pitch`.

Prakticky:

* **senzor vodorovně** (např. na rovné desce, pásku kolem trupu) → `gravity_axis=Z`
* **senzor svisle na těle** (rubní strana přilepená na záda) → `gravity_axis=Y` nebo `X`
* uchycení by se mělo od některé osy lišit nejvýše asi **15°** – jinak se
  výchylka promítá mezi kanály (chybový rozpočet, bod 4,
  [4.5](#45-chybový-rozpočet-a-omezení))

### 3.3 Doporučené upevnění

Senzor pevně (suchý zip, oboustranná pěna, bederní pás), aby mezi tělem a
senzorem nevznikal klouzavý pohyb. U měření laterální preference se hodí
kontrola svislosti podle `gravity_axis` a `gravity_ref` – náklon senzoru
okolo svislice se promítne do toho, která složka se jmenuje ML.

---

## 4. Firmware `imu_stream.ino`

### 4.1 Konfigurace

Konstanty jsou na začátku souboru, žádná magická čísla uvnitř kódu:

| Konstanta | Hodnota | Význam |
|---|---|---|
| `SAMPLE_RATE_HZ` | 50 | cílová vzorkovací frekvence |
| `SAMPLE_PERIOD_US` | 20 000 µs | perioda |
| `ALPHA` | 0,96 | koeficient komplementárního filtru (podíl gyroskopu) |
| `SERIAL_BAUD` | 115200 | UART0, 8N1, ASCII |
| `CALIB_SAMPLES` | 200 | klidových vzorků pro kalibraci (4 s při 50 Hz) |
| `CALIB_MIN_VALID` | 100 | podíl 50 %, jinak kalibrace selže |
| `CALIB_MAX_BIAS_DPS` | 5,0 °/s | mez přípustného průměrného biasu – větší hodnota = pohyb nebo vadný senzor |
| `ACCEL_MIN_G / ACCEL_MAX_G` | 0,25 / 2,00 g | kontrola, že akcelerometr odpovídá |
| `DISPLAY_PERIOD_MS` | 300 | překreslení TFT trvá ~13 ms, při 300 ms tedy ~4 % času |
| `RATE_WINDOW_MS` | 1000 | okno měření skutečné FS |
| `MAX_DT_FACTOR` | 4,0 | nejdelší integrovaný krok = 4·dt (80 ms) |
| `LONG_PRESS_MS / BUTTON_MIN_MS` | 600 / 50 | dlouhý stisk / ošetření otřesů kontaktů |

### 4.2 Časování smyčky

Vzorkování běží na **pevné časové síti**, ne na `delay()`:

```c
nextSampleUs += SAMPLE_PERIOD_US;              // obvyklý krok: o celou periodu
if ((int32_t)(nowUs - nextSampleUs) >= 0) { … } // až když je čas
```

Drobné zpoždění (čtení I2C, kresba TFT) se **nekumuluje**, protože plán
rostе o celou periodu od plánovaného času, nikoli od času skutečného.
Jestliže smyčka zpozdí o celou periodu a více (blokující `Serial`, delší
redraw), plán se obnoví od aktuálního času:

* nikdy nevznikne dávka řádků se stejným `timestamp_ms` ani timestamp „dopředu“,
* ztrácí se pouze **plánované sloty**, ne data – `dt` se počítá mezi
  **dvěma odeslanými řádky**, takže gyroskop integruje celou skutečnou dobu,
* krok delší než `MAX_DT_FACTOR·dt` (80 ms) se ořízne na tuto mez, aby
  filtr „naslepo“ neintegroval slepý interval; `#INFO` ve poli `dt_clamped`
  hlásí, **kolik odeslaných řádků** mělo `dt` ořeznuté. Jeden dlouhý výpadek
  tedy přidá jedničku, nikoli jednu za každý promeškaný slot – selhaná čtení
  se do počítadla záměrně nezapočítávají, aby nenaběhl třeba při kalibraci.

### 4.3 Matematika orientace

#### 4.3.1 Proč dvě složky, ne tři

Akcelerometr v klidu měří směr tížnicového vektoru, tedy **2 stupně volnosti**.
Rotaci kolem osy, ve které tížnice leží, z něj nezjistíte – numericky ověřeno:
velikost rotačního vektoru mezi `u` a `R_z(φ)·u` je přesně 0. Gyroskop ji
sice změří, ale bez korekce by se jeho chyba integrovala neomezeně, a pro
posturální sway je irelevantní. Výstupem firmware jsou proto **dvě složky
náklonu vztažené ke kalibrované referenci**.

#### 4.3.2 Náklon nezávislý na uchycení (minimální rotace)

Učebnicové vztahy

```
roll  = atan2(ay, az)
pitch = atan2(−ax, √(ay² + az²))
```

předpokládají, že tížnice splývá s osou `Z`, tj. že senzor leží vodorovně.
Při svislém uchycení na těle jeden z nich saturuje (při skutečné výchylce
20° vrací ~70° a pak klesá). Firmware proto počítá obecně:

$$
u = \frac{a}{\lVert a\rVert},\qquad
v = u \times u_0,\qquad
\varphi = \operatorname{atan2}\!\bigl(\lVert v\rVert,\; u\cdot u_0\bigr),\qquad
r = v\,\frac{\varphi}{\lVert v\rVert}
$$

kde $u_0$ je referenční jednotkový vektor tížnice změřený při kalibraci.
Vektor $r$ je **vektor minimální rotace** $u_0 \to u$: jeho směr je osa
rotace a jeho délka úhel. Protože je $r \perp u$, vždy leží v rovině obou
měřitelných os – a jeho složky podél těchto os jsou hledané úhly výchylky.

#### 4.3.3 Komplementární filtr

Filtr se aplikuje zvlášť na každou ze dvou složek, vždy proti gyroskopu
ve stejné ose. Diskrétní tvar (krok $k$, perioda $\Delta t = 20$ ms):

$$
\theta_k = \alpha\bigl(\theta_{k-1} + \omega_k\,\Delta t\bigr) + (1-\alpha)\,\varphi^{\text{acc}}_k,
\qquad \alpha = 0{,}96
$$

První člen je integrace gyroskopu (propouští dynamiku), druhý táhne výstup
k hodnotě z akcelerometru (odstraňuje drift). Přenos odpovídá vysokoprochodnímu
filtru na akcelerometrové větvi s mezním kmitočtem

$$
f_c = \frac{1-\alpha}{2\pi\,\alpha\,\Delta t}
    = \frac{0{,}04}{2\pi \cdot 0{,}96 \cdot 0{,}02}
    \approx 0{,}332\ \text{Hz},
\qquad \tau = -\frac{\Delta t}{\ln\alpha} \approx 0{,}49\ \text{s}
$$

Volba $\alpha = 0{,}96$ při 50 Hz tedy znamená: pod ~0,33 Hz věříme
gyroskopu (který netrpí vibračními artefakty upevnění), nad touto mezí
stahujeme výstup k akcelerometru (jehož chyba nedriftuje). Chyba v ustáleném
stavu, kterou způsobí zbytkový bias gyroskopu $b$, je

$$
\varepsilon_\infty = \frac{\alpha}{1-\alpha}\,b\,\Delta t = 0{,}48\,b\ [^\circ],
$$

takže pro rozpočet ±0,3° je nutné držet bias pod 0,62 °/s – proto kalibrace
odhaduje bias průměrem ze 200 klidových vzorků.

#### 4.3.4 Odečet složky podél tížnice

Protože rotace kolem tížnice je neměřitelná, nepatří do integrátoru. Ještě
před integrací se proto z vektoru úhlové rychlosti odečte složka ve směru
tížnice:

$$
w_k = \bigl(g_k - \text{bias}\bigr) - \bigl(\omega\cdot u\bigr)\,u ,
\qquad \omega\cdot u = (g_k-\text{bias})\cdot u
$$

Bez tohoto kroku by při šikmém uchycení (tížnice $u$ svírá s integrační osou
úhel $\beta$) rotace těla kolem svislice unášela i osy senzoru a jevila se
jako fiktivní náklon $0{,}48\,\omega\sin\beta$. Složka podél
tížnice se do CSV `gx,gy,gz` pořád posílá – hodí se ke kontrole biasu
a k detekci otáčení kolem svislice.

#### 4.3.5 Mapa výstupních kanálů

| osa tížnice (zjištěno při kalibraci) | `roll` | `pitch` | poznámka |
|---|---|---|---|
| `Z` – senzor vodorovně | $r_x$ | $r_y$ | shodné s učebnicovým roll/pitch |
| `Y` – senzor svisle, osa Y podél těla | $r_x$ | $r_z$ | |
| `X` – senzor svisle, osa X podél těla | $r_y$ | $r_z$ | |

Převod `roll`/`pitch` → anatomické osy ML/AP nedělá firmware, ale webová
aplikace ([6.5](#65-uchycení-znaménka-a-nulový-střed)).

### 4.4 Kalibrace nuly

Spouští se automaticky při startu, krátkým stiskem tlačítka M5 nebo znakem
`z`. Během kalibrace se CSV nezapisuje (`streamPaused`), aby se kalibrační
průběh nedostal do záznamu. Krok za krokem:

1. Načte se `CALIB_SAMPLES` = 200 vzorků ve **stejné** časové síti jako
   ostrý provoz (ne v 4ms `delay()` slučce).
2. Vzorky, kde `getAccelData`/`getGyroData` nevrátí `true` nebo kde je
   velikost zrychlení mimo 0,25…2,00 g, se zahodí. Je-li platných méně než
   `CALIB_MIN_VALID` = 100, kalibrace selže (`#ERR,cal-valid=…`) a
   **předchozí reference zůstává aktivní**.
3. Průměr gyroskopu → `gyroBias[]`; normalizovaný průměr zrychlení →
   `refGravity[]` (jednotkový vektor). Hodnoty se zapisují až po ověření,
   že jsou konečné, že velikost tížnice je v mezích a že velikost biasu
   nepřesáhla `CALIB_MAX_BIAS_DPS` (nad ní přišlo `#ERR,cal-gyro-bias` a
   reference se ponechá – kalibrovat „v ruce“ by dalo nulový bod s chybou
   v řádu stupňů). Brána chytá jen hrubý pohyb a vadný senzor – bias
   4,99 °/s, který projde, stále znamená trvalou chybu až 2,4° (viz
   [4.5](#45-chybový-rozpočet-a-omezení), bod 2).
4. Z `refGravity` se určí `gravity_axis` (osa s největší absolutní složkou)
   a `gravity_sign` (+1 / −1); filtrované úhly se vynulují, výchylka je od
   té chvíle relativní k této poloze.
5. Výsledek jde na linku jako `#ZERO` – viditelné `bias`, `gravity_ref`,
   `gravity_axis`, `gravity_sign` a počty `valid`/`attempted`.

Selhání kalibrace **nezastaví měření**: firmware dál vysílá z předchozí
(nebo výchozí $(0,0,1)$) reference, ale dá to vědět – na TFT oranžovým
`STAV: BEZI BEZ KALIBRACE` a na lince `#ERR,recalibrate-failed,reference-kept`.

### 4.5 Chybový rozpočet a omezení

Čísla v této sekci jsou odvozena z návrhu a ověřena **numerickou simulací**
(přesné Rodriguesovy rotace, gyroskop odvozený z akcelerometru,
$\Delta t = 20$ ms). Nejsou to hodnoty změřené na hardwaru – reálný rozpočet
zhoršují šum a vibrace upevnění.

| # | Jev | Rozsah / hodnota |
|---|---|---|
| 1 | Grupové zpoždění filtru ≈ $\Delta t/2$ = 10 ms ⇒ absolutní chyba sinusové výchylky $A\,2\pi f\,\Delta t/2$ | při $A=5^\circ$: 0,03° na 0,2 Hz; 0,13° na 0,5 Hz; 0,30° na 1 Hz – rozpočet ±0,3° platí do ~1 Hz |
| 2 | Zbytkový bias gyroskopu | ustálená chyba $0{,}48\,b$; pod 0,3° pro $b<0{,}62$ °/s. Brána `CALIB_MAX_BIAS_DPS` = 5 °/s je detektor pohybu/vady, ne záruka přesnosti – pustí i $b=4{,}99$ °/s, což je až 2,4° trvalé chyby. Slib ±0,3° drží jen při skutečném klidu a zahřátém senzoru |
| 3 | Integrace v osách senzoru (ne v momentálně rotované soustavě) | při výchylce kolem jedné osy je integrace přesná (0,02° až do 45°); na kuželové trajektorii max. chyba 0,16° při poloměru 2,5°, 0,31° při 5°, 0,62° při 10° – z větší části na svědomí zpoždění filtru (bod 1) |
| 4 | Výstupní kanály jsou složky podél os **senzoru** | při náklonu uchycení $\beta$ se výchylky promítají a velikost je podhodnocená: 0,17° při $\beta=15°$, 1,0° při $\beta=45°$; kolem 45° se navíc přepíná osa tížnice a kanály si vymění úlohu → uchycení volit do ~15° od osy |
| 5 | Vztah k učebnicovým vzorcům | pro výchylku kolem jedné osy shoda do $10^{-14}$ (0,1…80°); při současné výchylce se definice rozcházejí: (5°,5°) ≤ 0,01°, (30°,30°) −2,4° resp. +1,5° |
| 6 | Převrácené uchycení (tížnice ve směru −Z) | firmware udává spojitou výchylku (+20°), učebnicový pár saturuje na −160°; znaménko hlásí `#ZERO,gravity_sign` |
| 7 | Prodlení smyčky | vynechají se pouze plánované sloty, naměřená data se nezahazují; mezní krok `MAX_DT_FACTOR·dt` = 80 ms, nad něj se `dt` ořízne a zbytek rotace ztratí. Simulace při 30 °/s: ≤ 40 ms bez ztráty, 80 ms → 0,57°, 200 ms → 4,0°, 400 ms → 9,8°, výpadek I2C 0,2 s → 4,0°, 1,0 s → 27,1°. Chyba pak odezní s $\tau = 0{,}49$ s; počet ořeznutých řádků v `#INFO,dt_clamped` |
| 8 | Vnitřní offset knihovny | `M5.begin()` si pořizuje vlastní jednorázový offset gyroskopu. Točí-li se zařízením v okamžiku startu, rotace se do něj vstřebá a z klidu pak gyroskop jeví bias $-\omega_\text{boot}$; přesáhne-li `CALIB_MAX_BIAS_DPS`, padá boot i každé `z` – pomůže restart v klidu |
| 9 | Význam `measured_rate_hz` | je to vzorkovací frekvence filtru, ne odtok do USB – při `#STATE,paused` ukazuje ~50 Hz, ač hostitel nedostává žádné datové řádky |

---

## 5. Komunikační protokol

### 5.1 Datový řádek

ASCII, jeden vzorek na řádek, oddělovač `,`, desetinná tečka, konec řádku
**LF** (aplikace přijímá i CRLF). Rychlost **115200 Bd, 8N1**.

| Sloupec | Název | Jednotka | Formát `snprintf` | Význam |
|---|---|---|---|---|
| 1 | `timestamp_ms` | ms | `%lu` | čas od startu firmware (`millis()`) |
| 2 | `roll` | ° | `%0.3f` | složka náklonu podle mapy 4.3.5, relativní ke kalibraci |
| 3 | `pitch` | ° | `%0.3f` | druhá složka náklonu |
| 4–6 | `ax, ay, az` | g | `%0.4f` | lineární zrychlení v osách senzoru (1 g = 9,80665 m/s²) |
| 7–9 | `gx, gy, gz` | °/s | `%0.3f` | úhlová rychlost **po odečtení biasu** |

Příklad:

```
42180,1.234,-0.512,0.0211,-0.0089,0.9997,0.412,-0.118,0.031
```

Běžný řádek má ~60 znaků, řádky s plným rozsahem hodnot a maximálním
timestampem nejvýše ~85; při 50 Hz je to ~3 kb/s, linka má rezervu
řádově desetinásobnou.

### 5.2 Metadatové řádky

Začínají znakem `#`, takže se nedostanou mezi data; webová aplikace je
zpracuje zvlášť funkcí `handleMeta()` a použije je pro diagnostiku karty
senzoru.

| Řádek | Kdy | Obsah |
|---|---|---|
| `#INFO,...` | při startu a na příkaz `i` | `device`, `imu`, `firmware`, `sample_rate_hz` (jmenovitě), **`measured_rate_hz`** (skutečná FS filtru z okna 1 s – při pauze stále ~50 Hz), `alpha`, `gravity_axis`, `calibrated`, **`dt_clamped`** (počet odeslaných řádků s ořeznutým $\Delta t$), `columns`, `units` |
| `#ZERO,...` | po každé kalibraci | `valid`, `attempted`, `bias=[gx,gy,gz]`, `gravity_ref=[ax,ay,az]`, `gravity_axis`, `gravity_sign` |
| `#STATE,running` / `#STATE,paused` | při startu a při přepnutí pauzy (delší stisk nebo `p`) | stav streamu |
| `#HELP,...` | při startu a na `h` | seznam příkazů |
| `#BIAS,[bx,by,bz]` | na `b` | aktuální bias gyroskopu |
| `#ERR,…` | při poruše | `imu-not-responsive,accel_g=…`, `cal-valid=…,attempted=…`, `cal-gravity-mag=…`, `cal-gyro-bias=…,limit=…`, `recalibrate-failed,reference-kept`, `imu-read-failed`, `info-buffer-truncated`, `boot-calibration-failed,using-default-reference` |

### 5.3 Příkazy hostitele

Jeden znak + Enter z jakéhkoli terminálu (Arduino IDE, PuTTY, `echo z > COMx`).
Webová aplikace sama příkazy neposílá – má vlastní nulový střed
([6.4](#64-nulový-střed-firmware--aplikace)) a čte pouze z portu:

| Znak | Akce |
|---|---|
| `i` | vyslat `#INFO` |
| `z` | kalibrovat nulu (CSV se během kalibrace nepíše) |
| `p` | pauza / obnovení CSV streamu |
| `b` | vypsat bias gyroskopu |
| `h` | nápověda |

### 5.4 Pravidla parseru (platí i pro vlastní import souboru)

* Volitelné `\r` se ořízne, prázdné řádky se zahodí a řádky začínající `#`
  se jako data vůbec nevyhodnocují – jde o metadata (`handleMeta()`).
* Přicházející blok se dělí podle `\n` a nedokončený útržek se podrží
  v bufferu (`sensor.residual`) – při proudu z USB nesmí vzniknout
  rozpůlené číslo.
* Řádek musí mít **alespoň** 9 sloupců (přebytečné se ignorují) a prvních
  9 hodnot musí být konečných (`parseFloat` + `isFinite`); jinak se počítá
  do `parseErrors` a zahodí.
* Do záznamu (a tedy do statistik a exportu) se řádek dostane jen během
  záznamu; živé hodnoty pro terč a ukazatele se aktualizují pořád.

### 5.5 Obsluha poruch v firmwaru

* Čtení přes `readImu()` selže ⇒ **žádný datový řádek se nevyšle**. Hostitel
  vidí mezeru v datech, což je pravdivější než zmrazené hodnoty, které
  knihovna vrací po ztrátě I2C. `#ERR,imu-read-failed` se pošle nejvýše
  jednou za sekundu, aby trvalá porucha neucpala linku a nezpomalovala smyčku.
* Všechny řádky se sestavují do `lineBuf[320]`; protože GCC při oříznutí
  `snprintf` nevaruje, firmware délku kontroluje sám a při ořezu pošle
  `#ERR,info-buffer-truncated` místo utrženého protokolu (datový řádek se
  při ořezu pošle raději žádný, aby nevznikly neúplné sloupce).
* Nekonečné a nedefinované hodnoty se zahodí už při čtení (`readImu()`);
  filtr je navíc kontroluje znovu na vstupu a takový krok vynechá – ponechá
  naposledy platný směr tížnice a rozvíjí jen gyroskopem, aby se NaN
  nezačal násobit koeficientem $\alpha$ donekonečna.
* Výpadek čtení se dále projeví tak, že příští platný krok zahrne celou
  slepou dobu (a tedy se započítá do `dt_clamped`) – ztráta se neschová
  mlčky do zdánlivě zdravých dat s hezkým `dt`.
* Opakuje-li se `#ERR,cal-gyro-bias` i tehdy, když se zařízení evidentně
  nehýbe, je téměř jisté, že jde o vnitřní offset gyroskopu, který si knihovna
  pořídila při `M5.begin()` za pohybu (pozn. 8 v
  [4.5](#45-chybový-rozpočet-a-omezení)). Jediné řešení je zařízení odpojit a
  znovu spustit v klidu.

---

## 6. Webová aplikace `index.html`

### 6.1 Spuštění

Jediný soubor – stačí ho otevřít:

```
webapp/index.html       →   soubor double-clickem, nebo
                            chrome.exe "file:///…/webapp/index.html"
```

* **Prohlížeč:** Chrome nebo Edge (Vyžaduje **Web Serial API**). Firefox a
  Safari ho nemají – tam funguje simulátor, ale ne připojení hardwaru;
  aplikace na to sama upozorní.
* Web Serial vyžaduje „zabezpečený kontext“. `file://` jím v Chrome je;
  pokud by přesto prohlížeč port odmítl, aplikaci spusťte lokálně:
  `python -m http.server 8000` v adresáři `webapp` a otevřete
  <http://localhost:8000/>.
* Aplikace neběží na žádném serveru a nikam data neposílá – veškeré zpracování
  i export probíhá v prohlížeči.

### 6.2 Připojení více senzorů (panel 1 · Zdroje dat)

1. M5StickC č. 1 připojit k USB, stisknout **„Připojit senzor“**, v dialogu
   prohlížeče vybrat jeho port. Vznikne karta senzoru.
2. **Opakovat** pro každý další senzor – aplikace umí N zařízení současně
   (každé na svém portu; senzory se liší jen podle toho, ve kterém USB portu
   jsou zapojeny, proto je vhodné používat vždy tentýž port pro tentýž
   senzor).
3. Každý senzor má přiřazenou **barvu a tvar značky** podle slotu, které se
   nemění ani po vyfiltrování ostatních (barva sleduje entitu, ne pořadí).
4. **Zaškrtnutím karty** se senzor zapne/vypne: vypnutý senzor se nezobrazuje
   v terči, grafech ani statistikách. **Vždy musí zůstat alespoň jeden
   aktivní** – poslední zaškrtnutou kartu aplikace nevynechá a řekne proč.
5. „Odpojit vše“ zavře všechny porty, „Vymazat data“ smaže nasbíraná data
   (dotazem, ne tichem).

Doporučené rozložení ze zadání práce: **Senzor 1** bedra L3–L5,
**Senzor 2** hrudní, **Senzor 3** referenční (např. na pevném stojanu – slouží
jako kontrola, že „pohyb“ není pohyb stolu).

### 6.3 Simulátor (2 virtuální senzory)

Tlačítkem **„Spustit simulátor“** (nebo tlačítkem *Test* v záhlaví) se
vytvoří dva virtuální senzory, které produkují **text protokolu** – procházejí
tak úplně týmž parserem jako hardware.

| Simulovaný senzor | Uchycení | Model |
|---|---|---|
| `Sim 1 · Bedra L3–L5 (mírná preference vpravo)` | svisle | Ornsteinův–Uhlenbeckův proces ($\tau = 1{,}1$ s, $\sigma_{ML}=0{,}42^\circ$, $\sigma_{AP}=0{,}34^\circ$) + harmonické složky 0,31 Hz a 1,70 Hz (ML), 0,73 Hz a 2,10 Hz (AP) + **trvalý ML posun +0,65°** |
| `Sim 2 · Reference (symetrický)` | vodorovně | totéž bez posunu ($\tau = 1{,}4$ s) |

Trvalý posun +0,65° je to, co má detekovat laterální preference: Sim 1 musí
po dostatečně dlouhém záznamu vykazovat `pctRight > pctLeft` a textový
rozsudek „Pravá strana“, Sim 2 musí zůstat u „Symetrický postoj“. Generátor
je **deterministický** (seed `SIM_SEED = 20260428`), proto je self-test
v [9.4](#94-self-test-statistik) reprodukovatelný.

### 6.4 Nulový střed: firmware × aplikace

| Kde | Co udělá | Kdy používat |
|---|---|---|
| **Firmware** (`z`, krátký stisk M5) | vynuluje bias gyroskopu a **nastaví referenční orientaci** senzoru; výstupní `roll/pitch` jsou pak relativní k této poloze | vždy po připevnění na tělo, než začnete měřit |
| **Aplikace** („Kalibrovat vše (0,0)“, panel 2) | změří v nastavitelném okně (výchozí 1000 ms) průměr $(ML, AP)$ každého senzoru a uloží ho jako **ofset**, který se odečítá za mapováním | když jsou senzory popojené a chcete nulový bod všech sjednotit najednou, aniž byste sahali na tlačítka připevněných M5 |

Ofsety jsou součástí exportu (sloupce `offset_ml_deg`, `offset_ap_deg`)
a tlačítkem „Vymazat offsety“ se vrátí na nulu. Pozn.: aplikací nastavený
ofset **nezpřesní** integraci gyroskopu – ta běží na firmwaru; jen posune
nulu, ze které se statistiky počítají.

### 6.5 Uchycení, znaménka a nulový střed

Protože firmware posílá osy senzoru, přiřazení kanálů k anatomii dělá
aplikace. Na kartě senzoru se volí předvolba **Způsob uchycení** a ruční
přepínače; výsledek je vždy čitelně zapsaný (`ML = +roll, AP = −pitch`),
aby si to uživatel nemusel hádat:

```
ML = ±(swap ? pitch : roll) − offset_ML
AP = ±(swap ? roll  : pitch) − offset_AP
```

| Předvolba | prohodit osy | ML přehodit | AP přehodit |
|---|---|---|---|
| **Svisle na těle** (`vertical`) | ne | ne | **ano** |
| **Vodorovně** (`horizontal`) | ne | ne | ne |

**Zkouška znamének (30 sekund; krok 2–3 je povinný, 4–5 doporučeno):**

1. Stoupněte si, vyrovnejte se, proveďte nulový střed.
2. **Nakloňte se vědomě doprava** (na pravou nohu) a podržte 2 s.
3. V terči se značka musí posunout **doprava** a ukazatel `ML` musí být
   **kladný**. Není-li → zaškrtněte „ML přehodit“.
4. Totéž **dopředu** (k prstům, bez chůze): `AP` má být kladný
   (nebo záporný – podle toho, jak si konvenci zvolíte, ale budiž volba
   zapsána v protokolu o měření). Není-li → „AP přehodit“.
5. U laterální preference je tato zkouška **povinná**: prohozená znaménka
   obrátí i rozsudek „levá/pravá strana“.

### 6.6 Vizuální biofeedback

* **2D terč** – vodorovná osa ML, svislá AP, stupnice v °. Poloměr
  cílové zóny se mění číslem **„Cílový poloměr (°)“** (výchozí 4°, krok 0,5°).
  Značka senzoru je **uvnitř zóny** ⇒ vybarvení do „splněno“, **vně** ⇒ do
  „mimo“; stejný stav navíc vypíše tooltip (✓ uvnitř / ✗ vně), aby nezávisel
  pouze na barvě.
* **Stopa pohybu** – poslední úsek dráhy (nastavitelná délka, výchozí 6 s,
  vypínač „zobrazovat stopu pohybu“); každý senzor vlastní barvou a tvarem
  značky, takže se stopy i po překrytí dají rozlišit.
* **Ukazatel laterální symetrie** – vodorovná osa vlevo/vpravo, ukazatel na
  pozici `50 % + (pctRight − pctLeft)/2`, ikonou (◀ ● ▶) a textem
  (`Levá strana…` / `Symetrický postoj` / `Pravá strana…`) a stavovou barvou.
  Pod ním detail: `Vlevo x % · Vpravo y % · rozdíl ±z b · práh ±5 % ·
  průměrný ML posun …°`.
* **Časové grafy** (ML a AP zvlášť, jedno-okenní, okno 10/30/60/180 s nebo
  celý záznam) a **konfidenční elipsa** 95 % do terče.
* Barevnost se řídí jednotnými tokeny: kategorie (senzory) mají pevné
  přiřazení, status (dobře / špatně) má vlastní stupnici a ta se nikdy
  nepůjčuje pro „čtvrtý senzor“. Informace, kterou nese barva, se vždy
  opakuje ikonou nebo textem, takže zůstane čitelná i pro barvoslepost a
  při tisku. Světlý a tmavý režim jsou dvě samostatně volené sady – canvas
  čte stejné CSS proměnné jako rozvržení.

### 6.7 Nastavení vyhodnocování a tabulka statistik

Panel **4 · Nastavení vyhodnocování**:

| Prvek | Výchozí | Čeho se týká |
|---|---|---|
| Cílový poloměr (°) | 4,0 | skupina 3 (doba v zóně), zóna v terči |
| Práh symetrie (± %) | 5 | skupina 6 – textový rozsudek |
| Mrtvé pásmo ML (°) | 0,10 | skupina 6 – co se ještě nepočítá ani vlevo, ani vpravo |
| Vyhlazení rychlosti (ms) | 100 | skupiny 2 a 5 (špičková rychlost, jerk) |
| Délka stopy (s) / zobrazovat stopu | 6 / zapnuto | jen zobrazení |
| Okno grafů (s) | 30 | jen zobrazení |

Nad tabulkou jsou **zaškrtávací políčka šesti skupin** – odškrtnutá skupina
zmizí z tabulky i z exportu. Když jsou odškrtnuté všechny, tabulka se
nevyprázdní mlčky, ale zobrazí upozornění. Tabulka má sloupce po senzorech
a řádek **průměr aktivních senzorů**; hodnoty jsou v jednotkách a na
předem daný počet desetinných míst (aby šly porovnávat napříč záznamy).
Přepočet statistik běží nejvýše 4× za sekundu (250 ms) a kdykoli po změně
nastavení.

### 6.8 Diagnostika

**Karta senzoru** ukazuje vše, co je potřeba k diagnóze jednoho zařízení:

* štítek ze `#INFO` – `device`, `imu`, `sample_rate_hz`, osa tížnice,
  VID/PID USB mostu a údaj, zda jde o USB nebo simulátor,
* diagnostický řádek – počet vzorků v záznamu, počet přijatých řádků,
  **chyby parseru** (objeví se jen když nejsou nulové), rychlost příjmu
  počítaná z posledních ~200 vzorků záznamu a aktuální offset ML/AP,
* živé hodnoty ML, AP, r a stav „✓ v zóně / ✗ mimo zónu“,
* mapování kanálů (`ML = +roll, AP = −pitch`) a přepínače uchycení.

**Nahoře v záhlaví** je součtová rychlost příjmu (`x Hz přijato`), stav
záznamu, jeho délka a počet vzorků. Senzor, ze kterého 1 s nic nepřichází,
přejde do stavu „čekám data“ / „odpojeno“ – aplikace zamrzlé hodnoty
netváří jako živé.

---

## 7. Definice a vzorce statistik

Všechny definice odpovídají implementaci `computeStats()` v
`webapp/index.html`; registr `STAT_GROUPS` nese názvy, jednotky a přesnost,
které vidíte v tabulce i v exportu.

### 7.0 Společné označení a pravidla

* $x_i$ – hodnota kanálu ML (°), $y_i$ – hodnota kanálu AP (°) po mapování
  a odečtení ofsetu, $i = 1 \dots N$.
* $r_i = \sqrt{x_i^2 + y_i^2}$ – radiální výchylka.
* $\Delta t_i = (t_i - t_{i-1})/1000$ [s] – mezivzorková doba na **časové ose
  relace** (pro hardware i simulátor tutéž metriku, takže výstup ze
  simulátoru je statisticky srovnatelný s výstupem ze senzoru).
* **Vynechání vzorků (gap):** $\Delta t_i \le 0$ nebo $\Delta t_i > 0{,}25$ s.
  Jde o díru v datech, ne o zastavení záznamu – záznam běží dál, jen v ní
  chybí řádky (uvolněný kabel, výpadek I2C, vypnutá viditelnost senzoru).
  Přes mezery se nepočítají rychlosti, dráha ani čas v zóně – nedá se
  tvrdit, co se dělo uvnitř nich; jejich počet se hlásí jako `gaps`
  a exportuje se.
* **Efektivní doba** $T_\text{eff} = \sum_{i \in \text{platných}} \Delta t_i$
  – jmenovatel všech časových metrik (ne délka záznamu).
* **Vyhlazení pro derivace:** klouzavý průměr o $W$ vzorcích,
  $W = \operatorname{clamp}\!\bigl(\operatorname{round}(\text{smoothMs}/\Delta t_\text{nom}), 1, 200\bigr)$,
  při výchozích 100 ms a 50 Hz je $W = 5$. Vyhlazuje se **pouze poloha pro
  derivace**; dráha a výchylky se počítají z nevyhlazených dat (je to
  definice dráhy).

### 7.1 Skupina 1 – Velikost výchylky

| Ukazatel | Vzorec | Jednotka |
|---|---|---|
| Aktuální výchylka ML / AP / radiální | $x_N,\ y_N,\ r_N$ (žádný průměr – poslední vzorek) | ° |
| RMS výchylky ML | $\sqrt{\frac1N\sum x_i^2}$ | ° |
| RMS výchylky AP | $\sqrt{\frac1N\sum y_i^2}$ | ° |
| RMS celková | $\sqrt{\frac1N\sum (x_i^2 + y_i^2)}$ | ° |
| Průměrná radiální výchylka | $\bar r = \frac1N\sum r_i$ | ° |

RMS se počítá **bez odečtení střední hodnoty**, takže zahrnuje i trvalý
sklon (posturální offset). Chcete-li čistou variabilitu kolem průměru,
odečtěte nejprve $\bar x, \bar y$ – na to slouží skupina 6 (`Průměrný ML
posun`) a skupina 5 (elipsa kolem střední hodnoty).

### 7.2 Skupina 2 – Rychlost výchylky

Rychlost se počítá z vyhlazené polohy, aby ji neurčoval šum:

$$
v_{x,i} = \frac{\bar x_i - \bar x_{i-1}}{\Delta t_i},\qquad
v_{y,i} = \frac{\bar y_i - \bar y_{i-1}}{\Delta t_i},\qquad
\nu_i = \sqrt{v_{x,i}^2+v_{y,i}^2}
$$

| Ukazatel | Vzorec | Jednotka |
|---|---|---|
| Střední rychlost výchylky | $L / T_\text{eff}$, $L=\sum_{\text{platných}}\sqrt{\Delta x^2+\Delta y^2}$ | °/s |
| Střední rychlost ML / AP | $\bigl(\sum\lvert\Delta x\rvert\bigr)/T_\text{eff}$, resp. $\bigl(\sum\lvert\Delta y\rvert\bigr)/T_\text{eff}$ | °/s |
| Maximální špičková rychlost | $\max_i \nu_i$ | °/s |

Střední rychlost je tedy dráha dělená efektivním časem (a proto je
$2\bar\nu$ při kmitání tam a zpět), kdežto „špičková“ je extrém okamžité
rychlosti – proto se uvádějí obě.

### 7.3 Skupina 3 – Doba udržení požadované polohy

Cílová zóna je kruh $r \le R$ ($R$ = cílový poloměr).

$$
T_\text{in} = \sum_{i:\, r_i \le R,\ \text{platné}} \Delta t_i,\qquad
\text{relativní} = \frac{T_\text{in}}{T_\text{eff}}\cdot 100\ \%
$$

**Nejdelší nepřerušený interval** $T_\text{max}$: největší součet po sobě
jdoucích platných $\Delta t_i$ s $r_i \le R$. Běh se vynuluje, když
výchylka opustí zónu **nebo** když nastane přerušení záznamu
(interval delší než 0,25 s). Relativní čas se dělí $T_\text{eff}$, nikoli
délkou záznamu – jinak by se každá mezera v datech tvářila jako nezvládnutá
doba.

### 7.4 Skupina 4 – Rozsah pohybu (RoM)

$$
\text{P2P}_{ML} = \max x_i - \min x_i,\qquad
\text{P2P}_{AP} = \max y_i - \min y_i,\qquad
L = \sum_{\text{platných}} \sqrt{\Delta x^2 + \Delta y^2}
$$

P2P je plošný rozsah (nezohledňuje dráhu uvnitř něj); $L$ je skutečná
uražená dráha v °.

### 7.5 Skupina 5 – Stabilita pohybu

**95% konfidenční elipsa** (střed v bodě střední hodnoty, ne v nulovém
středu terče). Výběrová kovarianční matice s $n-1$:

$$
S = \begin{pmatrix} s_x^2 & s_{xy} \\ s_{xy} & s_y^2\end{pmatrix},\qquad
\lambda_{1,2} = \frac{\operatorname{{tr}}S}{2} \pm
\sqrt{\left(\frac{\operatorname{tr}S}{2}\right)^2 - \det S}
$$

Pro 2 stupně volnosti je kvantil $\chi^2_{0.95,\,2} = 5.991$, tedy

$$
a = \sqrt{5.991\,\lambda_1},\qquad b = \sqrt{5.991\,\lambda_2},\qquad
S_{95} = \pi a b = \pi \cdot 5.991 \cdot \sqrt{\det S}\ \ [\text{deg}^2]
$$

**Index plynulosti pohybu (Jerk RMS).** Derivace jdou v kaskádě
vyhlazená poloha → rychlost → zrychlení → jerk, vždy přes skutečné $\Delta t$
a jen v platných intervalech:

$$
j_{x,i} = \frac{a_{x,i} - a_{x,i-1}}{\Delta t_i},\quad
a_{x,i} = \frac{v_{x,i} - v_{x,i-1}}{\Delta t_i},\qquad
J_\text{RMS} = \sqrt{\frac1M\sum_i \bigl(j_{x,i}^2 + j_{y,i}^2\bigr)}\ \ [^\circ/\text{s}^3]
$$

$M$ je počet použitelných trojic po sobě jdoucích vzorků (proto $J_\text{RMS}$
potřebuje alespoň $W + 3$ vzorků; při nedostatku se namísto hodnoty objeví
„—“). Vyšší $J_\text{RMS}$ = trhanější korekce.

### 7.6 Skupina 6 – Laterální preference („stojná“ polovina těla)

**Krok 1 – mrtvé pásmo.** Výchylka bližší nule než $d$ (výchozí 0,10°) se
nepočítá ani na jednu stranu – drobný sway kolem nuly není důkaz preference:

$$
n_L = \#\{x_i < -d\},\qquad n_R = \#\{x_i > +d\}
$$

**Krok 2 – podíly.**

$$
p_L = \frac{n_L}{n_L + n_R}\cdot 100\ \%,\qquad
p_R = \frac{n_R}{n_L + n_R}\cdot 100\ \%
$$

Jmenovatel je $n_L+n_R$, **ne** $N$: tabulka tudíž odpovídá na otázku
„z doby, kdy byl trup vychýlen zprava nebo zleva, kolik z ní připadlo na
pravou stranu“. Doba strávená v mrtvém pásmu se záměrně vyčleňuje, proto
podíly nejsou doplňkem k „času ve středu“ a nelze je číst jako podíl z celkové
doby měření. (Podíl z celkové doby získáte záměnou jmenovatele $n_L+n_R$
za $N$ v `computeStats()`; pro práce se používá vždy jedna definice – ta
výše, jak je zaznamenána zde i v kódu.)

**Krok 3 – střední laterální poloha.** Průměr počítaný z **celé** délky
záznamu, tedy bez mrtvého pásma: $\bar x = \frac1N\sum x_i$ [°]. Kladná
hodnota znamená, že trup průměrně směřuje na stranu označenou „vpravo“ –
platí samozřejmě jen po zkoušce znamének
[6.5](#65-uchycení-znaménka-a-nulový-střed).

**Krok 4 – automatický rozsudek.** Rozhoduje **rozdíl v procentních bodech**

$$
\Delta = p_R - p_L
$$

$$
\text{rozsudek} =
\begin{cases}
\text{Symetrický postoj} & |\Delta| \le \text{práh (výchozí 5 b)}\\
\text{Pravá strana (preferovaná pravá stojná noha)} & \Delta > \text{práh}\\
\text{Levá strana (preferovaná levá stojná noha)} & \Delta < -\text{práh}
\end{cases}
$$

Práh je uživatelově nastavitelný („Práh symetrie (± %)“), aby šlo měnit
citlivost podle délky záznamu a souboru pacientů. Testy `A22…A25` v
self-testu drží obě hranice i obě strany.

### 7.7 Agregace více senzorů

Řádek „průměr aktivních senzorů“ je **aritmetický průměr hodnot jednotlivých
senzoru, neváženo** – všechny senzory mají stejnou vzorkovací frekvenci,
takže vážení počtem vzorků nic nepřináší. Textový ukazatel *strana* se
průměrovat nedá: vyhodnotí se znovu ze **průměrných** $p_L, p_R$ (a proto
může být agregát symetrický, i když jeden senzor preferuje pravou stranu –
v tabulce je pak vidět rozpor a v exportu zůstávají hodnoty za senzory).

---

## 8. Exportní formáty

### 8.1 `imu-data_<čas>.csv` – surová data všech senzorů v jednom souboru

Čistá data bez komentářů, hlavička je první řádek (čtou ji Excel, pandas
i R bez úprav), oddělovač `,`, desetinná tečka, konec řádku CRLF.
Exportují se všechny senzory se záznamem, i právě vypnuté.

| Skupina sloupců | Sloupce |
|---|---|
| identifikace | `sensor_id`, `sensor_label`, `source` (`serial`/`sim`), `mount` |
| **konfigurace měření** | `mapping` (např. `"ML = +roll,  AP = −pitch"` – text s čárkou je uvozen), `offset_ml_deg`, `offset_ap_deg` |
| čas | `t_session_ms` (od startu záznamu), `t_device_ms` (`timestamp_ms` ze senzoru) |
| surová data | `roll_deg`, `pitch_deg`, `ax_g`, `ay_g`, `az_g`, `gx_deg_s`, `gy_deg_s`, `gz_deg_s` |
| odvozené | `ml_deg`, `ap_deg`, `radius_deg`, `in_target_zone` (0/1 podle poloměru nastaveného při exportu) |

### 8.2 `imu-statistiky_<čas>.json` – strukturovaný přehled

```jsonc
{
  "meta": { "app", "protocol", "generated", "hardware", "filter",
            "activeSensors", "totalSamples", "sessionDurationS", "recording" },
  "settings": { "targetRadiusDeg", "symmetryThresholdPctPoints", "mlDeadbandDeg",
                "velocitySmoothingMs", "groupsIncluded": ["g1 1 · Velikost výchylky", …] },
  "metricCatalog": [ { "id": "g1", "title": "…",
                       "metrics": [ { "key", "label", "unit", "live" } ] } ],
  "sensors": [ { "id", "label", "source", "mount", "mapping",
                 "offsetMLdeg", "offsetAPdeg", "samples", "durationS",
                 "effectiveDurationS", "gaps", "smoothingWindowSamples",
                 "stats": { "<key>": <hodnota> } } ],
  "aggregated": { "<key>": <průměr aktivních senzorů> }
}
```

`metricCatalog` je v souboru záměrně proto, aby soubor byl i bez README
srozumitelný (klíč → název → jednotka). Exportují se jen zaškrtnuté skupiny.

### 8.3 `imu-statistiky_<čas>.csv` – tidy (dlouhý) formát

Řádek = jeden ukazatel pro jeden senzor nebo pro agregát:

```
# meta a settings jako komentářové řádky klíč=hodnota
scope,sensor_id,sensor_label,source,mount,mapping,samples,group_id,metric_key,metric_label,unit,value
sensor,1,Sim 1 · Bedra L3–L5 (mírná preference vpravo),sim,vertical,"ML = +roll,  AP = −pitch",10500,g6,pctRight,Čas vpravo,%,58.3
sensor,1,Sim 1 · Bedra L3–L5 (mírná preference vpravo),sim,vertical,"ML = +roll,  AP = −pitch",10500,g6,side,Vyhodnocení strany,,Pravá strana (preferovaná pravá „stojná“ noha)
aggregated,,,,,,21000,g6,pctRight,Čas vpravo,%,54.1
…
```

Hodnoty se zapisují s desetinnou tečkou na přesnost danou registrem metrik
(`4` desetinná místa, pokud si metrika nevyžádá jinak); textové hodnoty
(verdict strany) zůstávají textem a text obsahující čárku se loučí
uvozovkami podle RFC 4180. Formát je přímo čitelný pro `pandas.read_csv`
i kontingenční tabulku v Excelu.

---

## 9. Reprodukovatelné sestavení a ověření

### 9.1 Firmware – Arduino IDE

1. **Arduino IDE** 2.x. Do `Soubor → Předvolby → Další URL správce desek`
   přidejte `https://espressif.github.io/arduino-esp32/package_esp32_index.json`.
2. **Správce desek** → nainstalovat **esp32 by Espressif Systems** (≥ 2.0.0).
3. **Správce knihoven** → nainstalovat **M5StickCPlus2 by M5Stack**
   (přináší i M5GFX). Knihovna `M5Unified` funguje také – sketch používá jen
   API společné oběma (`M5.begin()`, `M5.Imu.getAccelData/getGyroData`,
   `M5.Display.*`, `M5.BtnA`); tlačítko je ošetřeno ruční detekcí hran,
   aby výsledek nezávisel na verzi knihovny.
4. **Nástroje → Vývojová deska:** `M5StickCPlus2` (případně
   `M5StickCPlus2 Unit Test` – obě mají stejný pin mapping).
5. Otevřít `firmware/imu_stream.ino`, **Nahrát**. Při prvním nahrávání se
   může trefit do resetu – při neúspěchu podrž tlačítko GPIO37 při
   startu nahrávání.
6. **Sériový monitor** 115200 Bd, ukončení řádku NL. Zařízení nejdřív
   proběhne úvodní kalibrací (200 vzorků = ~4 s, zařízení se nesmí hýbat),
   potom obvykle do 5 s od resetu pošle `#INFO`, `#HELP`, `#STATE,running`
   a datové řádky; displej ukazuje
   `STAV: STREAM BEZI`, `FS: 50 Hz mereno: ~50.00 Hz`, `vzorku: … osa g: …`
   a živé `R`/`P`.

**Rychlá kontrola firmware bez aplikace** – v terminálu zapsat:

```
i → #INFO,device=M5StickC_Plus2,imu=MPU6886,firmware=1.0.0,sample_rate_hz=50,alpha=0.96,
     gravity_axis=Y,calibrated=1,dt_clamped=0,columns=…,units=…
b → #BIAS,[0.0132,-0.0087,0.0041]
z → #ZERO,valid=198,attempted=200,bias=[…],gravity_ref=[…],gravity_axis=Y,gravity_sign=1.0
p → #STATE,paused / #STATE,running
```

### 9.2 Firmware – kontrola počtu vzorků a skutečné frekvence

`#INFO` hlásí `dt_clamped` – kolik odeslaných řádků mělo krok delší než 80 ms,
a proto musel být oříznutý. Málo, co se v tom projeví: připočte se právě
jednička za celý dlouhý výpadek (zablokovaný USB buffer, blokování smyčky),
ne jedna za každý ztracený vzorek. Kalibrace na číslo vliv nemá – `recalibrate()`
po sobě časovou síťovku i okno pro měření FS znovu ukotví.

Displej ukazuje `mereno:` v klouzavém okně 1 s. Pokud hodnota trvale klesá
pod 48 Hz, zvyšte `DISPLAY_PERIOD_MS` (případně překreslení dočasně vypněte
v `drawStatusScreen()`), nebo odeberte volitelné položky textu: překreslení TFT
je z drahých věcí v jinak rychlé smyčce jediná, co ohrožuje 20ms rozpočet.

### 9.3 Webová aplikace

Otevřít `webapp/index.html` (Chrome/Edge) → povolit oznámení portu →
„Připojit senzor“ pro každý M5StickC zvlášť. Bez hardwaru: „Spustit
simulátor“.

### 9.4 Self-test statistik

Aplikace obsahuje **40 kontrol** (`?selftest=1` v URL, tlačítko *Test*
v záhlaví, výsledek i v konzoli jako `SELFTEST`). Spustí simulátor, nechá
skutečným parserem projít 1400 vzorků dvěma senzory a ověří úlohy se známou
odpovědí i invarianty (kovarianční matice, poloosy a obsah elipsy, součet
časů, hranice symetrie z obou stran, mrtvé pásmo, parsování, okrajové
podmínky zkráceného záznamu).

Test se dá spustit i bez grafického rozhraní – headless Chrome:

```bash
chrome --headless=new --disable-gpu --no-sandbox \
  --user-data-dir=<prázdná_složka> \
  --enable-logging=stderr --v=0 --virtual-time-budget=45000 \
  --dump-dom "file:///…/webapp/index.html?selftest=1" 2>&1 | grep SELFTEST
```

Očekávaný výstup:

```
SELFTEST PASS – 40 kontrol prošle
SELFTEST_JSON {"result":"PASS","checks":40,"failed":[],"samples":1400,
  "sensors":[{"label":"Sim 1 · Bedra L3–L5 (mírná preference vpravo)","samples":700,"parseErrors":0},
             {"label":"Sim 2 · Reference (symetrický)","samples":700,"parseErrors":0}]}
```

Součástí je i kontrola, že počet chyb parseru zůstal 0 – simulátor tedy
generuje přesně takový protokol, jaký posílá firmware, a testovaným řetězcem
prošlo i parsování, ne jen matematika.

### 9.5 Postup měření (protokol pro sběr dat)

1. Připevnit senzory (viz [3.3](#33-doporučené-upevnění)), připojit k USB,
   počkat na `#INFO`.
2. V aplikaci zmáčknout „Připojit senzor“ pro každý senzor; pojmenovat
   (`Senzor 1 · Bedra L3–L5` apod.) a zvolit způsob uchycení.
3. **Kalibrovat** – na firmwaru (`z`/tlačítko, 4 s klidu) i v aplikaci
   („Kalibrovat vše (0,0)“).
4. Provést **zkoušku znamének** [6.5](#65-uchycení-znaménka-a-nulový-střed).
5. Nastavit cílový poloměr a práh symetrie, zaškrtnout skupiny statistik.
6. „Spustit záznam“ → zkouška (např. 60 s stoj na dvou nohou, 30 s na
   jedné noze, oči otevřené/zavřené) → „Zastavit záznam“.
7. „Surová data (CSV)“ + „Statistiky (CSV)“ + „Statistiky (JSON)“; k
   protokolu o měření přiložit i screenshot terče a hodnoty `#ZERO`
   (bez nich nejde měření zopakovat).
8. „Vymazat data“ až po exportu; před dalším měřením znovu kalibrovat.

---

## 10. Známá omezení

* **Neověřeno na hardwaru.** Firmware byl ověřen kontrolou syntaxe a
  varování (`-fsyntax-only -Wall -Wextra -Wformat=2`), simulací filtru
  a simulací časovače; chování reálného MPU6886 (šum, vibrační aliasing,
  teplotní drift biasu) změřeno nebylo – čísla v
  [4.5](#45-chybový-rozpočet-a-omezení) jsou analytická a simulační.
* **Žádný magnetometr, žádná 9osá fúze.** Záměrně: v místnosti s kovovou
  konstrukcí a vedením magnetometr nedá použitelnou Azimuth hodnotu a ke
  směru tížnice – tedy k tomu, co se vyhodnocuje – nic nepřidá.
* **Rotace kolem tížnice je neměřitelná** – u svisle položeného senzoru
  to znamená, že náklon kolem svislice těla se do výchylky nepromítne
  (a po odečtení axiální složky ani nepomýlí).
* **Laterální preference je odvozena z náklonu trupu, ne z tlaku na
  chodidla.** Říká „kam trup putuje“, nikoli „na kterou nohu jde zátěž“;
  ke kombinaci s tenzometrickou deskou ji lze doplnit, ale samotné IMU
  zátěž na nohou neměří.
* **Statistiky jsou počítány z celé délky záznamu** – krátké zkoušky je
  třeba zaznamenat jako samostatné záznamy (delší záznam „zředí“ i tu
  nejkratší nestabilitu).
* **Web Serial API** vyžaduje Chrome/Edge a souhlas uživatele s výběrem
  portu; opakované připojení stejného zařízení prohlížeč pamatuje, ale
  pořadí portů po odpojení kabelu se mění → senzory pojmenovávejte hned po
  připojení.
* **Kalibrace trvá 4 s a vyžaduje klid.** Odolává proti hrubému pohybu, ne
  proti pomalému otáčení (bias 4,99 °/s stále znamená chybu až 2,4°). Pokud
  se zařízení hýbalo už při `M5.begin()`, knihovna si do svého úvodního
  offsetu uloží rotaci a kalibrace pak padá znovu a znovu, i když už zařízení
  leží – jedině pomůže odpojení a restart v klidu. Bias gyroskopu se navíc
  mění s teplotou, proto se po zahřátí (řádově minuty) vyplatí stisknout `z`.
* **Maximální délka záznamu** je dána kapacitou `MAX_SAMPLES = 200000`
  vzorků na senzor (≈ 66 minut při 50 Hz); po naplnění se nejstarší vzorky
  zahazují, u dlouhých protokolů exportujte průběžně.

---

## 11. Citace

```
Seidlerová, R.: Hodnocení posturální stability pomocí inerciálních senzorů
M5StickC Plus2 (čip MPU6886). Diplomová práce, 2026.
Software: https://github.com/seidlerova/diplomka-imu-biofeedback
```

Software vznikl pro účely diplomové práce; firmware i aplikace jsou dodávány
bez jakékoli záruky a **nejsou zdravotnickým prostředkem** – nepoužívat pro
klinické rozhodování.
