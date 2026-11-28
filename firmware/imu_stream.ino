/*
 * ============================================================================
 *  imu_stream.ino
 *  ----------------------------------------------------------------------------
 *  Firmware pro M5StickC Plus2 (ESP32 + MEMS senzor MPU6886)
 *  Diplomová práce: Hodnocení posturální stability pomocí inerciálních senzorů
 * ----------------------------------------------------------------------------
 *  POPIS
 *  -----
 *  Skript vzorkuje akcelerometr a gyroskop senzoru MPU6886 konstantní
 *  frekvencí 50 Hz, komplementárním filtrem (alpha = 0,96) počítá dvě složky
 *  náklonu (Roll, Pitch) a každý vzorek posílá jako jeden CSV řádek na USB
 *  sériový port (UART0, 115200 Bd, ASCII, každý řádek ukončen LF):
 *
 *      timestamp_ms,roll,pitch,ax,ay,az,gx,gy,gz
 *
 *      timestamp_ms ... čas [ms] od startu firmware (millis())
 *      roll, pitch  ... složky náklonu [deg] vztažené k poslední kalibraci
 *      ax, ay, az   ... lineární zrychlení [g]  (1 g = 9,80665 m/s^2)
 *      gx, gy, gz   ... úhlová rychlost [deg/s] po odečtení biasu
 *
 *  Současně zobrazuje na vestavěném TFT displeji (1,14", 135 x 240 px) stav
 *  streamu, skutečnou vzorkovací frekvenci a živé hodnoty Roll / Pitch.
 *
 *  DATOVÝ MODEL – PROČ DVE, NE TŘI SLOŽKY NÁKLONU
 *  -----------------------------------------------
 *  Akcelerometr měří pouze směr tížnicového vektoru, tedy 2 stupně volnosti.
 *  Rotace kolem osy, ve které zrovna leží tížnice, je z akcelerometru
 *  nezjistitelná (numericky ověřeno – velikost rotačního vektoru je přesně 0).
 *  Učebnicové vztahy
 *
 *      roll  = atan2(ay, az)
 *      pitch = atan2(-ax, sqrt(ay*ay + az*az))
 *
 *  předpokládají, že tížnice splývá s osou Z, tj. že senzor leží VODOROVNĚ.
 *  Při svislém uchycení na těle (tížnice splývá s osou Y nebo X) se jeden
 *  z těchto vztahů stává necitlivým a saturuje se – při skutečné výchylce
 *  20 deg by vracel hodnotu 70 deg a dále klesal. Firmware proto pracuje s
 *  obecným, na uchycení nezávislým vyjádřením náklonu:
 *
 *      u     = a / |a|                       ... směr tížnice v osách senzoru
 *      u0    = reference změřená při kalibraci
 *      v     = u x u0
 *      angle = atan2(|v|, u . u0)
 *      r     = v * (angle / |v|)             ... minimální rotace u0 -> u
 *
 *  Vektor r je kolmý na tížnici, takže vždy leží v rovině obou měřitelných
 *  os – a právě jeho složky podél těchto dvou os jsou hledané úhly výchylky.
 *  Komplementární filtr se aplikuje na každou z nich zvlášť, s gyroskopem
 *  ve stejné ose. Pro vodorovné uchycení (tížnice = Z) je výsledek totožný
 *  s učebnicovým roll/pitch (odvození i numerické ověření viz README.md).
 *
 *  VÝSTUPNÍ KANALY PODLE UCHYCENÍ
 *  -------------------------------
 *      osa tížnice (zjištěno při kalibraci) |  roll  |  pitch
 *      -------------------------------------+--------+--------
 *      Z  (senzor vodorovně)                |  r.X   |  r.Y     <- učebnicové
 *      Y  (senzor svisle, Y podél těla)     |  r.X   |  r.Z
 *      X  (senzor svisle, X podél těla)     |  r.Y   |  r.Z
 *
 *  Převod kanálů roll/pitch na anatomické osy těla (mediolaterální,
 *  anteroposteriorní) zajišťuje webová aplikace podle zvoleného způsobu
 *  uchycení – firmware záměrně žádné anatomické mapování nedělá a může tak
 *  sloužit i pro jiné než dorzální snímání.
 *
 *  Označení sloupců gx, gy, gz: zapisuje se úhlová rychlost opravená o bias.
 *  Složka podél tížnice (při vodorovném uchycení gz) je pro samotný náklon
 *  neměřitelná – filtr ji odečítá – ale do CSV ji posíláme, protože se hodí
 *  ke kontrole biasu a k detekci otáčení kolem svislice.
 *
 *  PŘESNOST A OMEZENÍ
 *  ------------------
 *  Následující čísla jsou odvozena z návrhu a ověřena numerickou simulací
 *  (přesné Rodriguesovy rotace, z akcelerometru odvozený gyroskop, dt = 20 ms).
 *  Nejsou to hodnoty změřené na hardwaru – reálný rozpočet zhoršuje šum
 *  a vibrace senzoru.
 *
 *  1) Komplementární filtr má grupové zpoždění ≈ dt/2 = 10 ms. U sinusové
 *     výchylky o amplitudě A na kmitočtu f proto absolutně chybuje asi
 *     o A·2π·f·dt/2: při A = 5 deg je to 0,03 deg na 0,2 Hz, 0,13 deg na
 *     0,5 Hz a 0,30 deg na 1 Hz. Rozpočet ±0,3 deg tak platí do kmitočtu
 *     přibližně 1 Hz.
 *  2) Zbytkový bias gyroskopu b [deg/s] způsobí ustálenou chybu
 *     α/(1-α)·b·dt = 0,48·b [deg]; pod 0,3 deg zůstává pro b < 0,62 deg/s.
 *     Proto kalibrace odhaduje bias průměrem ze 200 klidových vzorků a když
 *     jeho naměřená velikost přesahuje CALIB_MAX_BIAS_DPS, kalibraci odmítne
 *     (označení #ERR,cal-gyro-bias) – takový výsledek znamená pohyb nebo
 *     vadný senzor, nikoli nulový bod. Brána 5 deg/s je detektor pohybu a
 *     vady, nikoli záruka přesnosti: pustí i bias 4,99 deg/s, což podle
 *     téhož vztahu obnáší ustálenou chybu až 2,4 deg. Slib ±0,3 deg platí
 *     jen tehdy, když zařízení po celou dobu kalibrace opravdu nedělá ani
 *     pohyb a je zahřáté.
 *  3) Integrace gyroskopu běží v osách senzoru, nikoli v momentálně
 *     rotované soustavě, a složka úhlové rychlosti podél tížnice se odečítá.
 *     Při výchylce kolem jedné osy je integrace přesná (numericky 0,02 deg
 *     až do 45 deg). Na kuželové trajektorii, kde se výchylka otáčí všemi
 *     směry, ukazuje simulace maximální chybu 0,16 deg při poloměru 2,5 deg,
 *     0,31 deg při 5 deg a 0,62 deg při 10 deg; větší část této chyby má na
 *     svědomí grupové zpoždění filtru (bod 1), nikoli samotná integrace.
 *  4) Výstupní kanály jsou složky rotačního vektoru podél os SENZORU. Je-li
 *     senzor uchycen pod úhlem β k dokumentované ose, promítá se jedna
 *     výchylka do druhé a výsledná velikost je podhodnocená – při β = 15 deg
 *     o 0,17 deg, při β = 45 deg již o 1,0 deg. Okolo 45 deg se navíc přepíná
 *     osa tížnice a kanály roll a pitch si vymění úlohu. Proto uchycení volit
 *     do cca 15 deg od některé z os X/Y/Z; skutečnou orientaci zjistíte z
 *     řádku #ZERO (gravity_ref, gravity_axis).
 *  5) S učebnicovými vzorci je identita přesná pro výchylku kolem jedné osy
 *     (ověřeno 0,1 až 80 deg se shodou do 1e-14). Při současné výchylce
 *     roll i pitch se obě definice rozcházejí až při velkých úhlech: při
 *     (5 deg, 5 deg) je rozdíl ≤ 0,02 deg, při (30 deg, 30 deg) již
 *     −2,4 deg resp. +1,5 deg. V rozsahu stoje do ±5 deg nemá vliv.
 *  6) Při převráceném uchycení (tížnice ve směru −Z) udává firmware spojitou
 *     výchylku (např. +20 deg), kde učebnicový pár saturuje na −160 deg.
 *     Znaménkovou konvenci kanálů oznamuje řádek #ZERO (gravity_sign).
 *  7) Při prodlení smyčky (kresba TFT, blokující serial) se plánovaný řádek
 *     vynechá, nikoli „dohoní“ – gyroskop se ale integruje přes celou
 *     skutečnou dobu, takže se ztrácejí pouze plánované sloty, ne naměřená
 *     data. Mezní doba kroku je MAX_DT_FACTOR·dt = 80 ms; delší intervaly se
 *     na tuto mez oříznou a zbytek rotace se ztratí. Simulace při 30 deg/s:
 *     prodlení do 40 ms bez ztráty, 80 ms → 0,57 deg, 200 ms → 4,0 deg,
 *     400 ms → 9,8 deg; výpadek I2C 0,2 s → 4,0 deg, 1,0 s → 27,1 deg.
 *     Počítadlo dt_clamped v #INFO hlásí počet ODESLANÝCH řádků, u kterých
 *     k ořezu došlo – jeden dlouhý výpadek tedy přidá jedničku, ne jednu za
 *     každý vynechaný slot (selhaná čtení se do něj záměrně nepočítají,
 *     aby počítadlo nenaběhlo třeba při kalibraci).
 *  8) Knihovna M5Unified si v M5.begin() dělá vlastní jednorázový offset
 *     gyroskopu (z NVS se nic nečte, saveOffsetToNVS() se zde nikdy nevolá,
 *     takže tento one-shot nastává při každém startu). Pohybuje-li se
 *     zařízením přesně v tuto chvíli, rotace se vstřebá do offsetu a z pohledu
 *     klidu pak gyroskop jeví zdánlivý bias −ω_boot. Přesáhne-li
 *     CALIB_MAX_BIAS_DPS, padá kalibrace při startu i při každém „z“; pomůže
 *     až restart bez pohybu.
 *  9) Hodnota measured_rate_hz v #INFO je vzorkovací frekvence filtru,
 *     ne odtok do USB: během #STATE,paused dál ukazuje ~50 Hz, i když
 *     hostitel žádné datové řádky nedostává.
 *
 *  KNIHOVNY
 *  --------
 *  Vyžadovaná knihovna: M5StickCPlus2 od M5Stack (Arduino Library Manager)
 *  a core ESP32 >= 2.0.0. Alternativní M5Unified nabízí shodné rozhraní
 *  M5.Imu / M5.Display. Skript používá pouze API společné oběma knihovnám
 *  (M5.begin(), M5.Imu.getAccelData/getGyroData, M5.Display.*, M5.BtnA);
 *  tlačítko je ošetřeno ruční detekcí hran, aby výsledek nezávisel na verzi
 *  knihovny.
 *
 *  OVLÁDÁNÍ
 *  --------
 *  Tlačítko M5 (GPIO 37):
 *      krátký stisk  ... kalibrace nuly (bias gyroskopu + referenční orientace)
 *      dlouhý stisk  ... pauza / obnovení CSV streamu (>= 600 ms)
 *  Sériové příkazy (jeden znak + Enter):
 *      h ... nápověda          i ... informace o zařízení (řádek #INFO)
 *      z ... kalibrace nuly    p ... pauza/obnovení      b ... dump biasu
 *  Řádky začínající '#' jsou metadata, nikoli data – parser je přeskočí.
 *
 *  POSTUP MĚŘENÍ
 *  -------------
 *  1. Nahraj firmware, připoj M5StickC k počítači a otevři sériový terminál.
 *  2. Připevni senzor na tělo a udržuj klid.
 *  3. Stiskni tlačítko M5 (nebo odešli znak 'z') a vyčkej na konec kalibrace
 *     (4 s, při pomalém TFT nejvýše o 5 s déle). Aktuální poloha je tím
 *     definována jako nulový bod; průběh vypisuje displej.
 *  4. Zaznamenávej; výstup je připraven k přímému importu do webové aplikace.
 * ============================================================================
 */

#include <M5StickCPlus2.h>

/* ========================================================================== */
/*  KONFIGURACE                                                                 */
/* ========================================================================== */

/** Cílová vzorkovací frekvence [Hz]. */
static const uint16_t SAMPLE_RATE_HZ   = 50;
/** Perioda vzorkování [us]. */
static const uint32_t SAMPLE_PERIOD_US = 1000000UL / SAMPLE_RATE_HZ;   // 20 000 us
/** Koeficient komplementárního filtru (podíl gyroskopu). */
static const float    ALPHA            = 0.96f;
/** Rychlost sériové linky [Bd]. */
static const uint32_t SERIAL_BAUD      = 115200;

/** Počet vzorků pro odhad biasu gyroskopu a reference při kalibraci (4 s při 50 Hz). */
static const uint16_t CALIB_SAMPLES   = 200;
/** Minimální počet platných vzorků kalibrace, jinak kalibrace selže. */
static const uint16_t CALIB_MIN_VALID = 100;
/**
 * Největší přípustná velikost průměrného biasu gyroskopu [deg/s].
 * Kalibruje se v klidu; typický bias MPU6886 je řádově desetiny deg/s.
 * Hodnota řádově vyšší znamená, že se zařízení hýbalo nebo je senzor vadný –
 * takový bias by podle vztahu 0,48·b způsobil chybu náklonu v degreech.
 */
static const float CALIB_MAX_BIAS_DPS = 5.0f;

/** Meze velikosti sebezrychlení [g] pro kontrolu, že akcelerometr odpovídá. */
static const float ACCEL_MIN_G = 0.25f;
static const float ACCEL_MAX_G = 2.00f;

/** Doba držení tlačítka pro dlouhý stisk [ms]. */
static const uint16_t LONG_PRESS_MS = 600;
/** Doba držení tlačítka proti otřesům kontaktů [ms]. */
static const uint16_t BUTTON_MIN_MS = 50;
/**
 * Interval obnovy displeje [ms]. Delší interval uvolní čas pro vzorkování:
 * jedno překreslení stavové obrazovky stojí v řádu 10–20 ms (vlastní měření
 * na 135x240 TFT), což je polovina až celá vzorkovací perioda. Při 300 ms
 * tak displej spotřebuje asi 5 % času a živé hodnoty se obmění 3x za sekundu,
 * což je na odečet stále dostatečné.
 */
static const uint16_t DISPLAY_PERIOD_MS = 300;
/** Délka okna pro měření skutečné frekvence [ms]. */
static const uint16_t RATE_WINDOW_MS = 1000;

/**
 * Nejdelší doba kroku, kterou ještě filtr integruje v reálné délce,
 * v násobcích nominální periody. Delší prodlení (zablokovaný serial,
 * watchdog, recalibrace) se ořezává – gyroskop by jinak „naslepo“ integroval
 * sekundu slepého pohybu. Oříznuté kroky se počítají a hlásí v #INFO.
 */
static const float MAX_DT_FACTOR = 4.0f;

static const float RAD2DEG = 57.29577951308232f;

/** Indexy os senzoru. */
enum Axis : uint8_t { AXIS_X = 0, AXIS_Y = 1, AXIS_Z = 2 };
static const uint8_t AXIS_COUNT = 3;
/** Písmenné označení os pro textové výstupy. */
static const char AXIS_NAME[AXIS_COUNT + 1] = "XYZ";

/* ========================================================================== */
/*  STAV                                                                        */
/* ========================================================================== */

/** Surový vzorek ze senzoru. */
struct ImuSample {
  float a[AXIS_COUNT];   // lineární zrychlení [g]
  float g[AXIS_COUNT];   // úhlová rychlost [deg/s]
};

/** Odhad biasu gyroskopu [deg/s]. */
static float gyroBias[AXIS_COUNT] = {0.0f, 0.0f, 0.0f};
/** Referenční (nulová) orientace – jednotkový vektor tížnice v osách senzoru. */
static float refGravity[AXIS_COUNT] = {0.0f, 0.0f, 1.0f};
/** Která osa senzoru splývá při kalibraci s tížnicí (není kolem ní měřitelná rotace). */
static uint8_t gravityAxis = AXIS_Z;
/** Směr tížnice na dané ose (+1 / -1); informační hodnota pro protokol. */
static float gravitySign = 1.0f;
/** Naposledy platný směr tížnice v osách senzoru (jednotkový). Používá se i v
 *  okamžicích, kdy je zrychlení vyhozeno (mimo rozsah / nedefinované), aby
 *  se dalo pokračovat v odečítání neměřitelné složky úhlové rychlosti. */
static float lastGravityDir[AXIS_COUNT] = {0.0f, 0.0f, 1.0f};

/** Filtrované úhly výchylky [deg] po jednotlivých osách; složka podél
 *  tížnicové osy zůstává nulová (není z akcelerometru měřitelná). */
static float tiltDeg[AXIS_COUNT] = {0.0f, 0.0f, 0.0f};

/** Výstupní kanály [deg]. */
static float rollDeg  = 0.0f;
static float pitchDeg = 0.0f;

/** Časování smyčky. */
static uint32_t nextSampleUs      = 0;
static uint32_t lastSampleUs      = 0;
static uint32_t lastDisplayMs     = 0;
static uint32_t rateWindowStartMs = 0;
static uint32_t rateWindowCount   = 0;
static float    measuredRateHz    = 0.0f;
static uint32_t sampleCounter     = 0;

/** Stavy. */
static bool streamPaused = false;
static bool calibrated   = false;
static bool imuFault     = false;
/** Počet kroků, u kterých byl skutečný dt oříznut na MAX_DT_FACTOR. */
static uint32_t dtClampCount = 0;
/** Kdy naposledy vyšla zpráva o poruchě čtení (mez vteřiny, aby se linka zaplavila opakovanými zprávami). */
static uint32_t lastFaultReportMs = 0;

/** Ruční detekce hran tlačítka. */
static bool     btnWasPressed   = false;
static uint32_t btnPressStartMs = 0;

/** Bufor pro sestavení řádku. Nejdelší řádek je #INFO: 250 znaků za normálního
 *  stavu, 259 v krajním případě (plný počet cifer počitadla dt_clamped a dlouhá
 *  hodnota measured_rate_hz) a ani s absurdní hodnotou frekvence nepřesáhne
 *  296. Datový řádek má nejvýš 85 znaků, #ZERO 140. Proto 320 B. Nástrojová
 *  řada GCC při oříznutí snprintfu nevaruje, proto návratovou hodnotu kontrolují
 *  sendInfo() a printCsvRow() samy. */
static char lineBuf[320];

/* ========================================================================== */
/*  POMOCNÉ FUNKCE                                                              */
/* ========================================================================== */

/**
 * @brief true, pokud jsou všechny tři složky konečné (ne NaN a ne nekonečno).
 *
 * Nedefinovaná hodnota by se integrací přenášela donekonečna (α·NaN = NaN),
 * tedy jeden takový vzorek by zničil celý záznam. Kontrola proto probíhá
 * už při čtení, ne až ve filtru.
 */
static bool isFiniteVec(const float v[AXIS_COUNT]) {
  return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

/**
 * @brief Načte jeden vzorek z MPU6886 (bias ještě není odečten).
 * @return false, jestliže čtení selhalo nebo vrátilo nedefinované hodnoty.
 *         Knihovna vrací při selhání I2C naposledy čtenou hodnotu, proto
 *         nestačí velikost vektoru – musíme respektovat i návratovou hodnotu.
 */
static bool readImu(ImuSample &out) {
  const bool ok = M5.Imu.getAccelData(&out.a[0], &out.a[1], &out.a[2])   // [g]
               && M5.Imu.getGyroData(&out.g[0], &out.g[1], &out.g[2]);   // [deg/s]
  return ok && isFiniteVec(out.a) && isFiniteVec(out.g);
}

/**
 * @brief Velikost vektoru.
 */
static float magnitude(const float v[AXIS_COUNT]) {
  return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

/**
 * @brief Odešle hotový textový řádek ukončený znakem LF ('\n').
 *
 * Text i konec řádku se posílají zvlášť a pouze jako LF. Dva bajty navíc
 * by na 115200 Bd stály jen ~174 us – drahá je režie druhého volání, které
 * by znovu procházelo formátováním řetězce. Webová aplikace akceptuje LF
 * i CRLF (znak \r při parsování ořízne).
 */
static void sendLine(const char *text) {
  Serial.print(text);
  Serial.write('\n');
}

/**
 * @brief Nahlásí poruchu čtení senzoru.
 *
 * Řádek #ERR se posílá nejméně s jednosekundovým odstupem: trvalé selhání
 * I2C by jinak zaplavilo sériovou linku a smyčku zpomalilo ještě víc.
 */
static void raiseImuFault(void) {
  imuFault = true;
  const uint32_t now = millis();
  if ((uint32_t)(now - lastFaultReportMs) >= 1000) {
    lastFaultReportMs = now;
    sendLine("#ERR,imu-read-failed");
  }
}

/**
 * @brief Mapuje filtrované složky na výstupní kanály roll a pitch.
 *
 * Vybere složky kolmé na osu tížnice podle tabulky na začátku souboru.
 */
static void mapTiltToOutput(void) {
  switch (gravityAxis) {
    case AXIS_Z:  rollDeg = tiltDeg[AXIS_X]; pitchDeg = tiltDeg[AXIS_Y]; break;
    case AXIS_Y:  rollDeg = tiltDeg[AXIS_X]; pitchDeg = tiltDeg[AXIS_Z]; break;
    case AXIS_X:  rollDeg = tiltDeg[AXIS_Y]; pitchDeg = tiltDeg[AXIS_Z]; break;
    default:      rollDeg = 0.0f;            pitchDeg = 0.0f;            break;
  }
}

/**
 * @brief Metadata o zařízení jako komentářový řádek #INFO.
 *
 * Webová aplikace řádek využije při připojování – zobrazí z něj název
 * zařízení, jmenovitou i právě naměřenou frekvenci, osu tížnice a výsledek
 * kalibrace, aby bylo vidět, že na portu běží očekávaný firmware.
 */
static void sendInfo(void) {
  const int n = snprintf(lineBuf, sizeof(lineBuf),
           "#INFO,device=M5StickC_Plus2,imu=MPU6886,firmware=1.0.0,"
           "sample_rate_hz=%u,measured_rate_hz=%0.2f,alpha=%0.2f,"
           "gravity_axis=%c,calibrated=%d,"
           "dt_clamped=%lu,"
           "columns=timestamp_ms,roll,pitch,ax,ay,az,gx,gy,gz,"
           "units=ms,deg,deg,g,g,g,deg_per_s,deg_per_s,deg_per_s",
           (unsigned)SAMPLE_RATE_HZ, (double)measuredRateHz, (double)ALPHA,
           AXIS_NAME[gravityAxis < AXIS_COUNT ? gravityAxis : (uint8_t)AXIS_Z],
           calibrated ? 1 : 0, (unsigned long)dtClampCount);
  /* Nástrojová řada GCC při oříznutí snprintfu nevaruje, proto si hlídku
     děláme sami – utržený protokol by se hledal špatně. */
  if (n < 0 || n >= (int)sizeof(lineBuf)) {
    sendLine("#ERR,info-buffer-truncated");
    return;
  }
  sendLine(lineBuf);
}

/**
 * @brief Nápověda k sériovým příkazům.
 */
static void sendHelp(void) {
  sendLine("#HELP,i=info,z=calibrate-zero,p=pause-toggle,b=dump-bias,h=this-help");
}

/* ========================================================================== */
/*  KALIBRACE NULY                                                              */
/* ========================================================================== */

/**
 * @brief Kalibrace nuly: průměrný bias gyroskopu + referenční orientace.
 *
 * Blokovací smyčka vzorkuje CALIB_SAMPLES vzorků VE STEJNÉ časové síti jako
 * běžný běh (shodná perioda), aby průměrování biasu bylo metodicky shodné
 * s následným měřením. Zařízení musí být v klidu a v poloze, která má být
 * považována za výchozí nulový bod (může být i 90 deg nakloněná – referenční
 * poloha se měří, nikoli předepisuje).
 *
 * Výsledky:
 *  - gyroBias[]   : průměrná hodnota gyroskopu v klidu (následně odečítána)
 *  - refGravity[] : jednotkový vektor tížnice -> nulový bod úhlů výchylky
 *  - gravityAxis  : osa splývající s tížnicí (určuje, které kanály jsou měřitelné)
 *
 * @return true při úspěchu, false při nedostatku platných vzorků.
 */
static bool calibrateZero(void) {
  double   sumG[AXIS_COUNT] = {0.0, 0.0, 0.0};
  double   sumA[AXIS_COUNT] = {0.0, 0.0, 0.0};
  uint16_t valid = 0;
  ImuSample s;

  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextColor(TFT_YELLOW, TFT_BLACK);
  M5.Display.setTextSize(2);
  M5.Display.setCursor(0, 14);
  M5.Display.println("KALIBRACE");
  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_SILVER, TFT_BLACK);
  M5.Display.setCursor(0, 44);
  // Vestavěný font M5GFX je ASCII -> texty na displeji záměrně bez diakritiky.
  M5.Display.println("Nehybat! Pockej chvilku.");

  /* Počet pokusů se vypisuje kvůli diagnostice – ukazuje, kolik period
     se nestihlo (pomalé TFT, blokující serial). */
  uint16_t attempted = 0;
  /* Časový strop: kdyby se periody stále nestíhaly, kalibrace nesmí běžet
     donekonečna. Obvyklá doba je CALIB_SAMPLES·perioda = 4 s, strop je o 5 s výš. */
  const uint32_t deadlineMs = millis() + (uint32_t)(CALIB_SAMPLES * SAMPLE_PERIOD_US / 1000) + 5000;

  while (valid < CALIB_SAMPLES && (int32_t)(millis() - deadlineMs) < 0) {
    while ((int32_t)(micros() - nextSampleUs) < 0) {
      yield();
    }
    attempted++;

    /* Vzorek se do průměru započítá jen tehdy, jestliže jsme ho stihli
       v rámci periody. Po prodlení (kresba TFT, blokující serial) by se
       stejná hodnota četla dvakrát a bias by byl nadhodnocen – takový
       pokus místo toho zopakujeme s obnovou časování. */
    const int32_t late = (int32_t)(micros() - nextSampleUs);
    nextSampleUs += SAMPLE_PERIOD_US;
    if (late > (int32_t)SAMPLE_PERIOD_US) {
      nextSampleUs = micros() + SAMPLE_PERIOD_US;
      continue;
    }

    /* Vyhození zjevně chybných vzorků (ztráta I2C, pokles napětí).
       readImu() vrací false už tehdy, kdyby čtení selhalo nebo vrátilo
       nedefinované hodnoty – další kontrola nad bytem tedy není potřeba. */
    if (!readImu(s)) {
      continue;
    }
    const float mag = magnitude(s.a);
    if (mag < ACCEL_MIN_G || mag > ACCEL_MAX_G) {
      continue;
    }
    for (uint8_t k = 0; k < AXIS_COUNT; k++) {
      sumG[k] += s.g[k];
      sumA[k] += s.a[k];
    }
    valid++;

    if ((valid % 10) == 0) {
      M5.Display.fillRect(0, 62, 160, 12, TFT_BLACK);
      M5.Display.setCursor(0, 62);
      M5.Display.printf("vzorku: %u / %u", (unsigned)valid, (unsigned)CALIB_SAMPLES);
    }
  }

  if (valid < CALIB_MIN_VALID) {
    snprintf(lineBuf, sizeof(lineBuf), "#ERR,cal-valid=%u,attempted=%u",
             (unsigned)valid, (unsigned)attempted);
    sendLine(lineBuf);
    return false;
  }

  /* Průměry se počítají do lokálních proměnných a teprve po ověření se
     uloží do aktivní reference. Kdyby průměr zrychlení vyšel nulový (pohyb
     během kalibrace), nesmí zůstat rozporuplný stav – oznamujeme chybu a
     ponecháváme předchozí, dosud funkční referenci. */
  float avgG[AXIS_COUNT], avgA[AXIS_COUNT];
  const float n = (float)valid;
  for (uint8_t k = 0; k < AXIS_COUNT; k++) {
    avgG[k] = (float)(sumG[k] / n);
    avgA[k] = (float)(sumA[k] / n);
  }

  const float refMag = magnitude(avgA);
  if (!isFiniteVec(avgA) || !isFiniteVec(avgG) ||
      refMag < ACCEL_MIN_G || refMag > ACCEL_MAX_G) {
    snprintf(lineBuf, sizeof(lineBuf), "#ERR,cal-gravity-mag=%0.4f,valid=%u",
             (double)refMag, (unsigned)valid);
    sendLine(lineBuf);
    return false;
  }

  /* Bias musí být malý – kalibruje se v klidu. Bez této pojistky by
     kalibrace během pohybu uložila bias v desítkách deg/s a filtr by pak
     podle vztahu 0,48·b trvale chyboval o celé stupně i desítky stupňů. */
  const float biasMag = magnitude(avgG);
  if (biasMag > CALIB_MAX_BIAS_DPS) {
    snprintf(lineBuf, sizeof(lineBuf), "#ERR,cal-gyro-bias=%0.3f,limit=%0.1f",
             (double)biasMag, (double)CALIB_MAX_BIAS_DPS);
    sendLine(lineBuf);
    return false;
  }

  for (uint8_t k = 0; k < AXIS_COUNT; k++) {
    gyroBias[k]   = avgG[k];
    refGravity[k] = avgA[k] / refMag;     // normalizace na jednotkový vektor
    lastGravityDir[k] = refGravity[k];
  }

  // Osa s největší složkou tížnice = osa, kolem které rotaci nelze měřit.
  gravityAxis = AXIS_Z;
  gravitySign = 1.0f;
  float maxAbs = -1.0f;
  for (uint8_t k = 0; k < AXIS_COUNT; k++) {
    const float absK = fabsf(refGravity[k]);
    if (absK > maxAbs) {
      maxAbs      = absK;
      gravityAxis = k;
      gravitySign = (refGravity[k] >= 0.0f) ? 1.0f : -1.0f;
    }
  }

  // Filtrované úhly vynulujeme – výchylka je od této chvíle relativní k referenci.
  for (uint8_t k = 0; k < AXIS_COUNT; k++) {
    tiltDeg[k] = 0.0f;
  }
  mapTiltToOutput();
  calibrated = true;

  snprintf(lineBuf, sizeof(lineBuf),
           "#ZERO,valid=%u,attempted=%u,bias=[%0.4f,%0.4f,%0.4f],"
           "gravity_ref=[%0.4f,%0.4f,%0.4f],gravity_axis=%c,gravity_sign=%0.1f",
           (unsigned)valid, (unsigned)attempted,
           (double)gyroBias[AXIS_X], (double)gyroBias[AXIS_Y], (double)gyroBias[AXIS_Z],
           (double)refGravity[AXIS_X], (double)refGravity[AXIS_Y], (double)refGravity[AXIS_Z],
           AXIS_NAME[gravityAxis], (double)gravitySign);
  sendLine(lineBuf);
  return true;
}

/**
 * @brief Rekalibrace vyvolaná za provozu (krátký stisk tlačítka nebo příkaz „z“).
 *
 * Kalibrace záměrně blokuje smyčku na dobu CALIB_SAMPLES period. To není
 * chyba, a proto se po ní obnoví časová síť i čas posledního použitého
 * vzorku od aktuálního času. Bez toho by příští vzorek bral čtyřsekundovou
 * blokaci jako krok, který byl třeba oříznout, a zkreslil počitadlo
 * `dt_clamped`, který má hlásit skutečné problémy.
 */
static void recalibrate(void) {
  const bool wasPaused = streamPaused;
  streamPaused = true;                  // během kalibrace neposíláme datové řádky
  const bool ok = calibrateZero();
  streamPaused = wasPaused;

  nextSampleUs      = micros();
  lastSampleUs      = nextSampleUs;
  rateWindowStartMs = millis();
  rateWindowCount   = 0;

  if (!ok) {
    /* Neplatná kalibrace: předchozí reference zůstává aktivní, ale hostitel
       to musí vědět – data dál plynou ze starého nulového bodu. */
    sendLine("#ERR,recalibrate-failed,reference-kept");
  }
}

/* ========================================================================== */
/*  KOMPLEMENTÁRNÍ FILTR                                                        */
/* ========================================================================== */

/**
 * @brief Jeden krok komplementárního filtru pro obě měřitelné složky náklonu.
 *
 * Predikce gyroskopem + korekce akcelerometrem, odděleně pro každou osu
 * kolmou na tížnici:
 *
 *   tilt_i(t) = alpha * ( tilt_i(t-dt) + omega_i * dt ) + (1 - alpha) * r_i(t)
 *
 * kde r_i je i-tá složka minimální rotace z referenční orientace (komentář
 * na začátku souboru). Mezní frekvence filtru je
 *
 *   fc = (1 - alpha) / (2 * pi * alpha * dt) = 0,332 Hz   (50 Hz, alpha = 0,96)
 *
 * tj. pomalá (statická) složka se přebírá z akcelerometru, rychlá
 * (dynamická) z gyroskopu.
 *
 * @param s         Surový vzorek (bias ještě není odečten).
 * @param dtSeconds Skutečná doba kroku [s] mezi posledníma dvěma vzorky.
 */
static void filterUpdate(const ImuSample &s, float dtSeconds) {
  /* Nedefinované vzorky sem za normálních okolností ani nedostanou (readImu()
     je zahodí), ale filtr je poslední brána – NaN by se integrací šířil
     celým záznamem. */
  if (!isFiniteVec(s.a) || !isFiniteVec(s.g)) {
    return;
  }

  const float mag = magnitude(s.a);
  const bool accelOk = (mag >= ACCEL_MIN_G && mag <= ACCEL_MAX_G);

  // 1) Aktuální směr tížnice v osách senzoru.
  float u[AXIS_COUNT];
  if (accelOk) {
    for (uint8_t k = 0; k < AXIS_COUNT; k++) {
      u[k] = s.a[k] / mag;
      lastGravityDir[k] = u[k];
    }
  } else {
    /* Bez rozumné velikosti zrychlení nemůžeme akcelerometrickou korekci
       použít. Směr tížnice přepneme na naposledy platný, aby bylo možné
       pokračovat v integraci gyroskopu bez skoku – a zároveň bez složky,
       která není měřitelná. */
    for (uint8_t k = 0; k < AXIS_COUNT; k++) {
      u[k] = lastGravityDir[k];
    }
  }

  /* Úhlová rychlost po odečtení biasu, zbavená složky podél tížnice.
     Ta je z akcelerometru neměřitelná a srovnání s ní filtr nedělá – kdyby
     zůstala v integrátoru, promítla by se trvalá rotace kolem svislice do
     obou výstupních kanálů jako fantomová výchylka (ustálená chyba
     α/(1-α)·ω·dt·sin β, kde β je odchylka uchycení od osy). */
  float w[AXIS_COUNT];
  const float wDotU = (s.g[AXIS_X] - gyroBias[AXIS_X]) * u[AXIS_X] +
                      (s.g[AXIS_Y] - gyroBias[AXIS_Y]) * u[AXIS_Y] +
                      (s.g[AXIS_Z] - gyroBias[AXIS_Z]) * u[AXIS_Z];
  for (uint8_t k = 0; k < AXIS_COUNT; k++) {
    w[k] = (s.g[k] - gyroBias[k]) - wDotU * u[k];
  }

  if (!accelOk) {
    for (uint8_t k = 0; k < AXIS_COUNT; k++) {
      if (k != gravityAxis) {
        tiltDeg[k] += w[k] * dtSeconds;
      }
    }
    mapTiltToOutput();
    return;
  }

  // 2) Minimální rotace reference -> aktuální orientace.
  //    atan2(|v|, u . u0) je numericky stabilnější než acos skalárního součinu.
  const float v[AXIS_COUNT] = {
      u[AXIS_Y] * refGravity[AXIS_Z] - u[AXIS_Z] * refGravity[AXIS_Y],
      u[AXIS_Z] * refGravity[AXIS_X] - u[AXIS_X] * refGravity[AXIS_Z],
      u[AXIS_X] * refGravity[AXIS_Y] - u[AXIS_Y] * refGravity[AXIS_X]
  };
  const float vNorm = magnitude(v);
  const float dot   = u[AXIS_X] * refGravity[AXIS_X] +
                      u[AXIS_Y] * refGravity[AXIS_Y] +
                      u[AXIS_Z] * refGravity[AXIS_Z];
  const float angleRad = atan2f(vNorm, dot);
  const float scaleDeg = (vNorm > 1e-6f) ? (angleRad * RAD2DEG / vNorm) : 0.0f;

  // 3) Predikce + korekce pro obě měřitelné osy.
  for (uint8_t k = 0; k < AXIS_COUNT; k++) {
    if (k == gravityAxis) {
      tiltDeg[k] = 0.0f;      // složka podél tížnice není měřitelná
      continue;
    }
    tiltDeg[k] += w[k] * dtSeconds;                                      // predikce
    tiltDeg[k]  = ALPHA * tiltDeg[k] + (1.0f - ALPHA) * (v[k] * scaleDeg);
  }

  /* Pojistka: kdyby výpočet přesto vrátil nedefinovanou hodnotu, vraťme
     se na údaj počitaný čistě z akcelerometru. */
  for (uint8_t k = 0; k < AXIS_COUNT; k++) {
    if (!isfinite(tiltDeg[k])) {
      tiltDeg[k] = v[k] * scaleDeg;
    }
  }

  mapTiltToOutput();
}

/* ========================================================================== */
/*  VÝSTUP                                                                      */
/* ========================================================================== */

/**
 * @brief Vytiskne jeden datový CSV řádek.
 *
 * Pořadí sloupců je součástí protokolu a nesmí se měnit bez úpravy parseru:
 *   1 timestamp_ms [ms], 2 roll [deg], 3 pitch [deg], 4 ax [g], 5 ay [g],
 *   6 az [g], 7 gx [deg/s], 8 gy [deg/s], 9 gz [deg/s]
 */
static void printCsvRow(uint32_t timestampMs, const ImuSample &s) {
  /* Nejdelší reálný řádek má ≈ 82 znaků; rezervu hlídáme jako u #INFO. */
  const int n = snprintf(lineBuf, sizeof(lineBuf),
           "%lu,%0.3f,%0.3f,%0.4f,%0.4f,%0.4f,%0.3f,%0.3f,%0.3f",
           (unsigned long)timestampMs,
           (double)rollDeg,  (double)pitchDeg,
           (double)s.a[AXIS_X], (double)s.a[AXIS_Y], (double)s.a[AXIS_Z],
           (double)(s.g[AXIS_X] - gyroBias[AXIS_X]),
           (double)(s.g[AXIS_Y] - gyroBias[AXIS_Y]),
           (double)(s.g[AXIS_Z] - gyroBias[AXIS_Z]));
  if (n < 0 || n >= (int)sizeof(lineBuf)) {
    return;                       // nikdy neposílat utržený počet sloupců
  }
  sendLine(lineBuf);
}

/**
 * @brief Obsluha sériového vstupu (neblokující, jeden znak na příkaz).
 */
static void handleSerialCommands(void) {
  while (Serial.available() > 0) {
    const int c = Serial.read();
    if (c < 0) {
      break;
    }
    switch ((char)c) {
      case 'i': case 'I':
        sendInfo();
        break;
      case 'h': case 'H':
        sendHelp();
        break;
      case 'b': case 'B':
        snprintf(lineBuf, sizeof(lineBuf), "#BIAS,[%0.4f,%0.4f,%0.4f]",
                 (double)gyroBias[AXIS_X], (double)gyroBias[AXIS_Y], (double)gyroBias[AXIS_Z]);
        sendLine(lineBuf);
        break;
      case 'z': case 'Z':
        recalibrate();
        break;
      case 'p': case 'P':
        streamPaused = !streamPaused;
        sendLine(streamPaused ? "#STATE,paused" : "#STATE,running");
        break;
      default:
        break;                          // \r, \n, mezery – ignorovat
    }
  }
}

/* ========================================================================== */
/*  DISPLEJ                                                                     */
/* ========================================================================== */

/**
 * @brief Vykreslení stavové obrazovky (rotace 1 => 240 x 135 px).
 *
 * Jednotlivé oblasti se před překreslením vymažou obdélníkem, čímž zmizí
 * zbytky předchozích hodnot. Celý displej se nemaže – nedochází k blikání
 * a kreslení neubírá časovou přesnost vzorkování.
 */
static void drawStatusScreen(void) {
  const uint16_t w = M5.Display.width();

  // Horní lišta
  M5.Display.fillRect(0, 0, w, 16, TFT_NAVY);
  M5.Display.setTextColor(TFT_WHITE, TFT_NAVY);
  M5.Display.setTextSize(1);
  M5.Display.setCursor(3, 2);
  M5.Display.print("M5StickC Plus2 | MPU6886");

  // Stav streamu
  M5.Display.fillRect(0, 18, w, 14, TFT_BLACK);
  if (imuFault) {
    M5.Display.setTextColor(TFT_RED, TFT_BLACK);
    M5.Display.setCursor(3, 20);
    M5.Display.print("STAV: CHYBA SENZORU (I2C)");
  } else if (streamPaused) {
    M5.Display.setTextColor(TFT_ORANGE, TFT_BLACK);
    M5.Display.setCursor(3, 20);
    M5.Display.print("STAV: POZASTAVENO");
  } else if (!calibrated) {
    /* Data počítaná z výchozí reference (0,0,1) vypadají platně – proto se
       nekalibrovaný stav musí dostat na povrch na displeji i do protokolu. */
    M5.Display.setTextColor(TFT_ORANGE, TFT_BLACK);
    M5.Display.setCursor(3, 20);
    M5.Display.print("STAV: BEZI BEZ KALIBRACE");
  } else {
    M5.Display.setTextColor(TFT_LIME, TFT_BLACK);
    M5.Display.setCursor(3, 20);
    M5.Display.print("STAV: STREAM BEZI");
  }

  // Frekvence, počet vzorků, osa tížnice
  M5.Display.setTextColor(TFT_SILVER, TFT_BLACK);
  M5.Display.setCursor(3, 38);
  M5.Display.printf("FS: %u Hz  mereno: %0.2f Hz",
                    (unsigned)SAMPLE_RATE_HZ, (double)measuredRateHz);
  M5.Display.setCursor(3, 52);
  M5.Display.printf("vzorku: %lu  osa g: %c  alpha=%0.2f",
                    (unsigned long)sampleCounter,
                    AXIS_NAME[gravityAxis < AXIS_COUNT ? gravityAxis : (uint8_t)AXIS_Z],
                    (double)ALPHA);

  // Živé hodnoty
  M5.Display.setTextColor(TFT_CYAN, TFT_BLACK);
  M5.Display.setTextSize(2);
  M5.Display.setCursor(3, 72);
  M5.Display.printf("R %7.2f", (double)rollDeg);
  M5.Display.setCursor(3, 100);
  M5.Display.printf("P %7.2f", (double)pitchDeg);
  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_DARKGREY, TFT_BLACK);
  M5.Display.setCursor(150, 78);
  M5.Display.print("deg (roll)");
  M5.Display.setCursor(150, 106);
  M5.Display.print("deg (pitch)");
}

/* ========================================================================== */
/*  TLAČÍTKO – ruční detekce hran                                               */
/* ========================================================================== */

/**
 * @brief Detekce krátkého a dlouhého stisku tlačítka M5 bez verzí-závislého API.
 *
 * Krátký stisk (< LONG_PRESS_MS) spustí kalibraci, dlouhý přepne pauzu.
 * Reakce nastává až při uvolnění, aby dlouhý stisk nebyl vyhodnocen
 * jako kalibrace.
 */
static void handleButton(void) {
  const bool pressed = M5.BtnA.isPressed();
  const uint32_t now = millis();

  if (pressed && !btnWasPressed) {
    btnPressStartMs = now;                        // náběžná hrana
  } else if (!pressed && btnWasPressed) {         // sestupná hrana – uvolnění
    const uint32_t heldMs = now - btnPressStartMs;
    if (heldMs >= LONG_PRESS_MS) {
      streamPaused = !streamPaused;
      sendLine(streamPaused ? "#STATE,paused" : "#STATE,running");
    } else if (heldMs >= BUTTON_MIN_MS && !imuFault) {
      recalibrate();
    }
  }
  btnWasPressed = pressed;
}

/* ========================================================================== */
/*  PŘÍSTUPOVÉ BODY ARDUINA                                                     */
/* ========================================================================== */

void setup(void) {
  M5.begin();
  Serial.begin(SERIAL_BAUD);
  delay(150);                       // klidový čas po resetu přes USB

  M5.Display.setRotation(1);        // na šířku, 240 x 135 px
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setTextSize(1);
  M5.Display.setCursor(3, 3);
  M5.Display.println("Init IMU stream...");

  // Kontrola, že akcelerometr vůbec odpovídá (v klidu musí být ~1 g).
  ImuSample probe;
  const bool responsive = readImu(probe);
  const float mag = magnitude(probe.a);
  if (!responsive || mag < ACCEL_MIN_G || mag > ACCEL_MAX_G) {
    imuFault = true;
    M5.Display.setTextColor(TFT_RED, TFT_BLACK);
    M5.Display.setCursor(3, 24);
    M5.Display.printf("IMU bez odpovedi, |a|=%0.3f g", (double)mag);
    snprintf(lineBuf, sizeof(lineBuf), "#ERR,imu-not-responsive,accel_g=%0.4f", (double)mag);
    sendLine(lineBuf);
  }

  // Úvodní kalibrace – zařízení se v té chvíli nesmí hýbat.
  if (!imuFault && !calibrateZero()) {
    M5.Display.setTextColor(TFT_ORANGE, TFT_BLACK);
    M5.Display.setCursor(3, 24);
    M5.Display.println("KALIBRACE SELHALA - STISKNI M5");
    sendLine("#ERR,boot-calibration-failed,using-default-reference");
  }

  nextSampleUs      = micros();
  lastSampleUs      = nextSampleUs;
  rateWindowStartMs = millis();
  rateWindowCount   = 0;

  sendInfo();
  sendHelp();
  sendLine(streamPaused ? "#STATE,paused" : "#STATE,running");
  drawStatusScreen();
}

void loop(void) {
  /* M5.update() musí běžet v každém průběhu: aktualizuje stav tlačítek.
     Bez něj isPressed() čte vždy 0, takže by ovládání tlačítkem bylo mrtvé. */
  M5.update();
  handleSerialCommands();
  handleButton();

  /* --- Vzorkovací smyčka s kompenzací kumulativního časového posunu -----
     Plán se posouvá o celou periodu, takže se drobné zpoždění nekumuluje.
     Pokud smyčka zpozdí o celou periodu a více (blokovaný serial, TFT redraw,
     watchdog), plán se obnovuje od aktuálního času – nikdy tak nevznikne
     dávka řádků se stejným timestampem ani timestamp „dopředu“. Ztrácí se
     přitom pouze plánované sloty, ne data: gyroskop se integruje přes celou
     skutečnou dobu mezi dvěma odeslanými řádky (viz dtSeconds výše). */
  const uint32_t nowUs = micros();
  if ((int32_t)(nowUs - nextSampleUs) >= 0) {
    const int32_t behind = (int32_t)(nowUs - nextSampleUs);
    if (behind < (int32_t)SAMPLE_PERIOD_US) {
      nextSampleUs += SAMPLE_PERIOD_US;          // obvyklý krok: o jednu periodu
    } else {
      nextSampleUs = nowUs + SAMPLE_PERIOD_US;   // dohánění: obnovit plán od teď
    }

    ImuSample s;
    if (!readImu(s)) {
      /* Žádný řádek se nevyšle – hostitel vidí mezeru v datech, což je
         pravdivější než zmrazené hodnoty, které knihovna vrací po ztrátě
         I2C. Hlásí to raiseImuFault(), nejvýše jednou za sekundu.
         lastSampleUs se ZDE záměrně neposouvá: gyroskop se v době výpadku
         nečetl, takže příští platný krok musí obejmout celou slepou dobu.
         Ta se pak objeví v dt_clamped a hostitel ji vidí i jako mezeru
         v časové řadě – nic se neztratí mlčky. */
      raiseImuFault();
    } else {
      imuFault = false;

      /* Doba kroku se měří od posledního skutečně použitého vzorku. */
      const float nominal = (float)SAMPLE_PERIOD_US * 1e-6f;
      float dtSeconds = (float)(nowUs - lastSampleUs) * 1e-6f;
      if (dtSeconds <= 0.0f) {
        dtSeconds = nominal;                    // micros() se nevrátilo
      } else if (dtSeconds > MAX_DT_FACTOR * nominal) {
        /* Slepé intervaly (zablokovaný serial, watchdog, výpadek I2C) se
           v celé délce integrovat nenechají – vychylka by se v nich počítala
           naslepo. Ořez zaznamenáme, ať je na lince vidět. */
        dtSeconds = MAX_DT_FACTOR * nominal;
        dtClampCount++;
      }
      lastSampleUs = nowUs;

      filterUpdate(s, dtSeconds);

      if (!streamPaused) {
        printCsvRow(millis(), s);
      }

      // Měření skutečné vzorkovací frekvence v posuvném okně.
      rateWindowCount++;
      const uint32_t windowMs = millis() - rateWindowStartMs;
      if (windowMs >= RATE_WINDOW_MS) {
        measuredRateHz    = (float)rateWindowCount * 1000.0f / (float)windowMs;
        rateWindowStartMs = millis();
        rateWindowCount   = 0;
      }
      sampleCounter++;
    }
  }

  if ((uint32_t)(millis() - lastDisplayMs) >= DISPLAY_PERIOD_MS) {
    lastDisplayMs = millis();
    drawStatusScreen();
  }

  yield();     // předání řídicí úloze ESP32 (IDLE), proti hláškám watchdogu
}
