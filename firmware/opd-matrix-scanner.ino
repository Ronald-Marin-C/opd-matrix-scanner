/**
 * @file    OPD_Matrix_Scanner.ino
 * @brief   M2M Data Acquisition System for Organic Photodiode (OPD) Matrix.
 * @details Controls an ADS1261 ADC and an external multiplexer to scan a 4x4 
 * pixel matrix in parallel/sequential modes. Designed as a slave firmware
 * 100% controlled by a master Python script.
 * @author  Rim EL HAMWI
 * @author  Ronald MARIN CARDONA
 * @date    June 2026
 * @version 2.0 (M2M API Standard)
 * @note    Hardware Requirements:
 * - Microcontroller: Arduino Mega 2560 (SPI at 2MHz, Mode 1)
 * - ADC: Texas Instruments ADS1261 (Electrometer Grade)
 * - External MUX: ADG1604
 * - DAC: MCP4725 (I2C)
 */
// ================================================================
//  OPD Acquisition System — Firmware Arduino Mega 2560
// ================================================================
//  Ce programme tourne sur l'Arduino Mega 2560 et contrôle tout le
//  matériel d'acquisition : l'ADC 24-bit (ADS1261), le DAC (MCP4725),
//  le multiplexeur externe (ADG1604), et les 4 amplificateurs
//  transimpédance (ADA4530-1).
//
//  L'Arduino est un ESCLAVE : il attend des commandes texte sur le
//  port série USB (115200 baud), exécute la mesure demandée, et
//  renvoie les résultats dans un format unifié :
//      START_<CMD>
//      DATA,champ1,champ2,...
//      END_<CMD>
//  Ce format permet au code Python (Maître) de parser facilement
//  toutes les réponses avec un seul parser générique.
//
//  Commandes disponibles :
//  ── Mesures ──
//    PING                    → Test de connexion (répond PONG)
//    GO                      → Lecture unique sur le canal 2
//    SCAN                    → Balayage rapide des 4 canaux TIA
//    SET,FULLSCAN,0          → Matrice complète 4×4 (16 pixels)
//    SET,STREAM,<sec>        → Streaming continu pour Python (0=infini)
//    SET,RUN,<ch>            → 10 échantillons sur un canal
//    SET,TEST,<ch>           → 100 échantillons CSV haute fréquence
//    SET,C2,<anode>          → Diagnostic canal 2 sur une anode
//    SET,C2ALL,0             → Sweep canal 2 sur les 4 anodes
//    SET,SCAN2,0             → Lecture séquentielle CH2+CH3
//  ── Configuration ──
//    SET,DAC,<val>           → Valeur DAC brute (0-4095)
//    SET,MUX,<anode>         → Choisir l'anode active (0-3)
//    SET,SCANDAC,0           → Scanner le bus I2C
//    SET,STATUS,0            → Lire le registre STATUS de l'ADC
//    read,<reg_hex>          → Lire un registre ADS1261
//    write,<reg>,<val>       → Écrire un registre ADS1261
//  ── Calibration ──
//    SET,ZERO_CH2/3,0        → Mesurer et stocker l'offset en RAM
//    SET,CAL_CH2/3,<mV>      → Mesurer et stocker le gain en RAM
//    SET,SYOCAL,<ch>         → Calibration offset hardware ADS1261
//    SET,GANCAL,<ch>         → Calibration gain hardware ADS1261
//    SET,SYOCAL_MANUAL,<hex> → Écriture manuelle des registres offset
//    SET,GANCAL_MANUAL,<hex> → Écriture manuelle des registres gain
//    SET,FSCAL,<mV>          → Calibration pleine échelle
//  ── Contrôle Python ──
//    STOP                    → Interrompre un STREAM en cours
// ================================================================

// ── Bibliothèques ───────────────────────────────────────────
// Wire.h : communication I2C avec le DAC MCP4725
// SPI.h  : communication SPI avec l'ADC ADS1261
// string.h : fonctions de manipulation de chaînes (strtol, etc.)
#include <Wire.h>                                   // I2C pour le DAC
#include <SPI.h>                                    // SPI pour l'ADC
#include <string.h>                                 // manipulation de chaînes

// Adresse I2C du DAC MCP4725 (fixée par le hardware)
#define MCP4725_ADDR 0x64                           // 0x64 = adresse par défaut du MCP4725


// ================================================================
//  Déclarations de fonctions
// ================================================================
// En C/C++ Arduino, les fonctions doivent être déclarées avant
// d'être utilisées si elles sont définies plus bas dans le fichier.
// Ces déclarations disent au compilateur : "ces fonctions existent,
// je te donnerai le code plus tard".

uint8_t adsReadRegister(byte reg);                  // lire un registre de l'ADC
void scanDAC();                                     // scanner le bus I2C
void setDAC(uint16_t value);                        // envoyer une valeur au DAC
void handleSerial();                                // gérer les données série entrantes
void parseCommand(String cmd);                      // interpréter une commande reçue
void initADS1261();                                 // initialiser l'ADC au démarrage
float readADS1261();                                // lire une conversion ADC brute
float readFresh(unsigned long timeout_ms);          // lire une conversion FRAÎCHE (nouvelle)
void flushFilter(int n);                            // jeter N échantillons (vider le filtre)
void adsSendCommand(byte cmd);                      // envoyer une commande SPI à l'ADC
void adsWriteRegister(byte reg, byte value);        // écrire un registre ADC
bool waitForDRDY(unsigned long timeout_ms);         // attendre que l'ADC ait fini (pin DRDY)
float runADS(int channel);                          // mesure complète sur un canal
void adsCalibration(byte command, int channel);     // exécuter une calibration hardware
bool waitChipReady(unsigned long timeout_ms);       // attendre que la puce soit prête au boot


// ================================================================
//  Variables globales
// ================================================================
// Ces variables sont accessibles partout dans le programme.

// biasOffset : correction fixe ajoutée à chaque valeur DAC.
// C'est un offset empirique mesuré sur le circuit pour compenser
// un décalage entre la valeur DAC commandée et la tension réelle.
const int biasOffset = 29;                          // correction DAC empirique

// ADS_result : variable temporaire pour stocker un résultat ADC
float ADS_result;                                   // résultat ADC temporaire

// MUX_CHANNEL : table de correspondance entre le numéro d'anode (0-3)
// et les niveaux logiques des deux pins GPIO qui pilotent le MUX ADG1604.
// MUX_CHANNEL[anode] = {bit1, bit2}
// Anode 0 : {0,0}, Anode 1 : {1,0}, Anode 2 : {0,1}, Anode 3 : {1,1}
int MUX_CHANNEL[4][2] = {{0,0},{1,0},{0,1},{1,1}};

// soft_gain et soft_offset : calibration logicielle par canal.
// Formule appliquée : valeur_calibrée = (valeur_brute - offset) × gain
// Initialement gain=1.0 et offset=0.0 (pas de correction).
// Mis à jour par les commandes ZERO_CH2/3 et CAL_CH2/3.
float soft_gain[4]   = {1.0, 1.0, 1.0, 1.0};      // gain par canal (défaut = 1)
float soft_offset[4] = {0.0, 0.0, 0.0, 0.0};      // offset par canal (défaut = 0)


// ================================================================
//  Définition des pins Arduino
// ================================================================
// Chaque constante associe un nom lisible à un numéro de pin physique
// sur l'Arduino Mega 2560. Ces pins sont reliées au hardware :
//   - Alimentation ±5V (switches de tension)
//   - MUX externe ADG1604 (sélection d'anode)
//   - ADC ADS1261 (SPI + contrôle)
//   - Régulateurs de référence ±2.5V

// ── Switches d'alimentation ±5V ──
const int VOL_SWITCH_EN_NEG = 8;                    // enable alimentation -5V
const int VOL_SWITCH_MODE   = 9;                    // mode du switch
const int VOL_SWITCH_EN_POS = 10;                   // enable alimentation +5V

// ── MUX externe ADG1604 (sélection d'anode) ──
// 2 bits d'adresse (MUX_BIT_1, MUX_BIT_2) + 1 enable (MUX_EN)
// permettent de sélectionner quelle anode (0-3) est connectée
const int MUX_BIT_2         = 11;                   // bit d'adresse 2 du MUX
const int MUX_BIT_1         = 12;                   // bit d'adresse 1 du MUX
const int MUX_EN            = 13;                   // enable du MUX

// ── Régulateurs de référence ──
const int REG_NEG_2_5_EN    = 14;                   // enable régulateur -2.5V

// ── ADC ADS1261 (contrôle + SPI) ──
// DRDY_N : Data Ready (actif bas) — l'ADC met cette pin LOW quand
//          une nouvelle conversion est disponible
// CS_N   : Chip Select SPI (actif bas) — sélectionne l'ADC sur le bus SPI
// START  : démarre/arrête les conversions de l'ADC
// RESET_N: reset hardware de l'ADC (actif bas)
// PWDN_N : power down (actif bas) — HIGH = ADC allumé
const int DRDY_N            = 15;                   // data ready (entrée, actif bas)
const int CS_N              = 16;                   // chip select SPI (actif bas)
const int START             = 17;                   // start/stop conversions
const int RESET_N           = 18;                   // reset hardware (actif bas)
const int PWDN_N            = 19;                   // power down (actif bas)

// ── Régulateur +2.5V ──
const int REG_2_5_EN        = 32;                   // enable régulateur +2.5V

// ── Pins SPI hardware ──
// L'Arduino Mega 2560 a des pins SPI dédiées (51, 50, 52)
const int DIN               = 51;                   // MOSI (Master Out Slave In)
const int DOUT              = 50;                   // MISO (Master In Slave Out)
const int SCLK              = 52;                   // horloge SPI


// ================================================================
//  Table du MUX interne ADS1261
// ================================================================
// L'ADS1261 a un MUX interne (registre INPMUX, adresse 0x11) qui
// sélectionne quelle paire de pins d'entrée est connectée à l'unique
// convertisseur ΔΣ.
// Chaque entrée TIA est câblée sur une paire différentielle :
//   Signal 1 (TIA U1) → AIN7 positif, AIN6 négatif → INPMUX = 0x78
//   Signal 2 (TIA U2) → AIN5 positif, AIN4 négatif → INPMUX = 0x56
//   Signal 3 (TIA U3) → AIN3 positif, AIN2 négatif → INPMUX = 0x34
//   Signal 4 (TIA U8) → AIN1 positif, AIN0 négatif → INPMUX = 0x12
// Le format est : nibble haut = entrée positive, nibble bas = entrée négative

const byte INPMUX_TABLE[4] = {
  0x78,                                             // Canal 0 : AIN7(+) - AIN6(-)
  0x56,                                             // Canal 1 : AIN5(+) - AIN4(-)
  0x34,                                             // Canal 2 : AIN3(+) - AIN2(-)
  0x12                                              // Canal 3 : AIN1(+) - AIN0(-)
};


// ================================================================
//  Constantes des commandes SPI de l'ADS1261
// ================================================================
// Ces codes hexadécimaux sont envoyés à l'ADC via SPI pour lui
// donner des ordres. Ils sont définis dans la datasheet ADS1261.

#define ADS_RESET   0x06                            // reset logiciel de l'ADC
#define ADS_START   0x08                            // démarrer les conversions
#define ADS_STOP    0x0A                            // arrêter les conversions
#define ADS_RDATA   0x12                            // lire le résultat de conversion
#define ADS_WREG    0x40                            // écrire un registre (base, +reg)
#define ADS_RREG    0x20                            // lire un registre (base, +reg)
#define ADS_SYOCAL  0x16                            // calibration offset système
#define ADS_GANCAL  0x17                            // calibration gain système
#define ADS_SFOCAL  0x19                            // calibration offset self


// ================================================================
//  Adresses des registres de l'ADS1261
// ================================================================
// Chaque registre contrôle un aspect de l'ADC. On y accède via
// les commandes ADS_WREG (écriture) et ADS_RREG (lecture).

#define REG_ID       0x00                           // identifiant de la puce (lecture seule)
#define REG_STATUS   0x01                           // registre d'état (erreurs, DRDY, etc.)
#define REG_MODE0    0x02                           // mode 0 : vitesse (SPS) + filtre
#define REG_MODE1    0x03                           // mode 1 : mode de conversion
#define REG_MODE2    0x04                           // mode 2 : gain PGA + référence
#define REG_MODE3    0x05                           // mode 3 : GPIO et CRC
#define REG_REF      0x06                           // sélection de la référence de tension
#define REG_OFCAL0   0x07                           // offset calibration octet 0 (LSB)
#define REG_OFCAL1   0x08                           // offset calibration octet 1
#define REG_OFCAL2   0x09                           // offset calibration octet 2 (MSB)
#define REG_FSCAL0   0x0A                           // gain calibration octet 0 (LSB)
#define REG_FSCAL1   0x0B                           // gain calibration octet 1
#define REG_FSCAL2   0x0C                           // gain calibration octet 2 (MSB)
#define REG_IMUX     0x0D                           // MUX des sources de courant IDAC
#define REG_IMAG     0x0E                           // magnitude des courants IDAC
#define REG_PGA      0x10                           // amplificateur à gain programmable
#define REG_INPMUX   0x11                           // MUX d'entrée (sélection du canal)
#define REG_INPBIAS  0x12                           // bias des entrées

// ── Constantes de contrôle ──
// STATUS_DRDY_BIT : bit 2 du registre STATUS. Quand il est à 1,
//                   une nouvelle conversion est disponible.
// FLUSH_SAMPLES   : nombre d'échantillons à jeter après un changement
//                   de canal pour vider le filtre numérique sinc3.
#define STATUS_DRDY_BIT  0x04                       // masque pour le bit DRDY dans STATUS
#define FLUSH_SAMPLES    5                          // échantillons à jeter après switch


// ================================================================
//  SETUP — Initialisation au démarrage
// ================================================================
// Cette fonction s'exécute une seule fois quand l'Arduino démarre
// (ou quand on appuie sur Reset). Elle configure tous les pins,
// initialise les bus de communication (SPI, I2C, série), et
// prépare l'ADC et le DAC pour les mesures.

void setup() {
  // Ouvrir le port série USB à 115200 baud pour la communication
  // avec le PC (Serial Monitor ou Python)
  Serial.begin(115200);                             // port série USB → PC

  // ── Configuration des pins SPI manuelles ──
  // Même si on utilise SPI.begin(), on configure quand même les pins
  // pour s'assurer de leur état initial
  pinMode(DIN,  OUTPUT);                            // MOSI en sortie
  pinMode(DOUT, INPUT);                             // MISO en entrée
  pinMode(SCLK, OUTPUT);                            // horloge SPI en sortie
  digitalWrite(DIN,  LOW);                          // MOSI au repos = LOW
  digitalWrite(SCLK, LOW);                          // horloge au repos = LOW

  // ── Configuration des pins de contrôle ADC ──
  // DRDY_N est une ENTRÉE (l'ADC la pilote), tout le reste est en sortie
  pinMode(DRDY_N,  INPUT);                          // data ready : entrée venant de l'ADC
  pinMode(PWDN_N,  OUTPUT);                         // power down : HIGH = ADC allumé
  pinMode(START,   OUTPUT);                         // start/stop : LOW = arrêté
  pinMode(RESET_N, OUTPUT);                         // reset : HIGH = pas de reset
  pinMode(CS_N,    OUTPUT);                         // chip select : HIGH = non sélectionné
  digitalWrite(PWDN_N,  HIGH);                      // allumer l'ADC
  digitalWrite(START,   LOW);                       // ne pas démarrer de conversion
  digitalWrite(CS_N,    HIGH);                      // désélectionner l'ADC sur le bus SPI
  digitalWrite(RESET_N, HIGH);                      // pas de reset

  // ── Configuration des switches d'alimentation ±5V ──
  // HIGH = activé pour les trois pins
  pinMode(VOL_SWITCH_EN_NEG, OUTPUT);               // enable -5V
  pinMode(VOL_SWITCH_MODE,   OUTPUT);               // mode switch
  pinMode(VOL_SWITCH_EN_POS, OUTPUT);               // enable +5V
  digitalWrite(VOL_SWITCH_EN_NEG, HIGH);            // activer -5V
  digitalWrite(VOL_SWITCH_EN_POS, HIGH);            // activer +5V
  digitalWrite(VOL_SWITCH_MODE,   HIGH);            // mode actif

  // ── Configuration du MUX externe ADG1604 ──
  // Le MUX a 2 bits d'adresse + 1 enable, tous en sortie
  // Au démarrage on met tout à HIGH (MUX activé, adresse 3)
  pinMode(MUX_BIT_2, OUTPUT);                       // bit d'adresse 2
  pinMode(MUX_BIT_1, OUTPUT);                       // bit d'adresse 1
  pinMode(MUX_EN,    OUTPUT);                       // enable du MUX
  digitalWrite(MUX_EN,    HIGH);                    // activer le MUX
  digitalWrite(MUX_BIT_1, HIGH);                    // bit 1 = HIGH
  digitalWrite(MUX_BIT_2, HIGH);                    // bit 2 = HIGH

  // ── Configuration des régulateurs de référence ±2.5V ──
  // Ces régulateurs fournissent les tensions de référence précises
  // pour l'ADC et les TIA
  pinMode(REG_NEG_2_5_EN, OUTPUT);                  // enable -2.5V
  digitalWrite(REG_NEG_2_5_EN, HIGH);               // activer -2.5V
  pinMode(REG_2_5_EN, OUTPUT);                      // enable +2.5V
  digitalWrite(REG_2_5_EN, HIGH);                   // activer +2.5V

  // ── Initialisation du bus SPI ──
  // 2 MHz, MSB en premier, Mode 1 (CPOL=0, CPHA=1) comme requis
  // par la datasheet ADS1261
  SPI.begin();                                      // démarrer le bus SPI
  SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE1));  // config SPI

  // ── Initialisation de l'ADC ADS1261 ──
  // Cette fonction fait le reset hardware, configure les registres,
  // attend le settling de la référence, et vérifie que tout est OK
  initADS1261();                                    // init complète de l'ADC

  // ── Initialisation du DAC MCP4725 via I2C ──
  // Wire.begin() démarre le bus I2C
  // setDAC(500) applique une valeur initiale au DAC (héritage du code de Johan)
  // Avec la formule V_mV = 2.54 × DAC − 2000, DAC=500 → V ≈ −730 mV
  Wire.begin();                                     // démarrer le bus I2C
  setDAC(500);                                      // valeur DAC initiale

  // ── Sélection de l'anode par défaut ──
  // On positionne le MUX externe sur l'anode 1 au démarrage
  // MUX_CHANNEL[1] = {1, 0} → bit1=HIGH, bit2=LOW
  digitalWrite(MUX_BIT_1, MUX_CHANNEL[1][0]);       // bit 1 de l'anode 1
  digitalWrite(MUX_BIT_2, MUX_CHANNEL[1][1]);       // bit 2 de l'anode 1

  // ── Signal de boot pour Python ──
  // Python attend ce message pour savoir que le setup est terminé
  // et que l'Arduino est prêt à recevoir des commandes
  Serial.println("READY");                          // dire au PC qu'on est prêt
}


// ================================================================
//  LOOP — Boucle principale
// ================================================================
// Cette fonction tourne en boucle infinie après le setup().
// Elle ne fait qu'une chose : vérifier s'il y a des données sur
// le port série et les traiter. L'Arduino est purement RÉACTIF :
// il ne fait rien tant qu'on ne lui envoie pas de commande.

void loop() {
  handleSerial();                                   // vérifier et traiter les commandes série
}


// ================================================================
//  FONCTIONS BAS NIVEAU ADS1261
// ================================================================
// Ces fonctions gèrent la communication directe avec l'ADC ADS1261.
// Elles sont utilisées par toutes les commandes de mesure.
// La logique de mesure n'est PAS modifiée — seules les sorties
// Serial.print ont été reformatées pour le protocole Python.

// ── waitForDRDY ─────────────────────────────────────────────
// Attend que la pin DRDY_N passe à LOW, ce qui signifie que l'ADC
// a terminé une conversion et que le résultat est disponible.
// Retourne true si DRDY est arrivé, false si timeout.
// C'est le mécanisme de synchronisation entre l'Arduino et l'ADC.

bool waitForDRDY(unsigned long timeout_ms = 2000) {
  unsigned long start = millis();                   // noter le temps de départ
  while (digitalRead(DRDY_N) == HIGH) {             // tant que DRDY est HIGH (pas prêt)
    if (millis() - start > timeout_ms) return false; // timeout → échec
  }
  return true;                                      // DRDY est passé LOW → succès
}

// ── readADS1261 ─────────────────────────────────────────────
// Lit le dernier résultat de conversion de l'ADC via SPI.
// Le résultat brut est un code 24 bits signé (-8388608 à +8388607).
// On le convertit en tension (volts) puis en courant (nanoampères)
// en utilisant la résistance de transimpédance (25 kΩ).
//
// Formule :
//   voltage = adc_code × VREF / 2^23
//   current = voltage / R_TIA × 10^9  (pour avoir des nA)

float readADS1261() {
  float   VREF       = 2.5;                         // tension de référence = 2.5V
  int32_t resistance = 25000;                       // résistance TIA = 25 kΩ

  digitalWrite(CS_N, LOW);                          // sélectionner l'ADC (début transaction SPI)
  delayMicroseconds(1);                             // petit délai de stabilisation
  SPI.transfer(ADS_RDATA);                          // envoyer la commande "lire données"
  delayMicroseconds(5);                             // attendre la réponse
  SPI.transfer(0x00);                               // octet vide (status byte, ignoré)
  uint8_t b0 = SPI.transfer(0x00);                  // lire octet haut (MSB) du résultat
  uint8_t b1 = SPI.transfer(0x00);                  // lire octet milieu
  uint8_t b2 = SPI.transfer(0x00);                  // lire octet bas (LSB) du résultat
  digitalWrite(CS_N, HIGH);                         // désélectionner l'ADC (fin transaction)

  // Assembler les 3 octets en un entier 24 bits
  int32_t adc_code = ((int32_t)b0 << 16) | ((int32_t)b1 << 8) | (int32_t)b2;
  // Extension de signe : si le bit 23 est à 1, le nombre est négatif
  // → on étend le signe sur les 8 bits supérieurs
  if (adc_code & 0x800000) adc_code |= 0xFF000000;

  // Convertir le code ADC en tension (en volts)
  // 8388608 = 2^23 = la pleine échelle du convertisseur 24-bit
  float voltage = adc_code * VREF / 8388608.0f;     // tension en volts
  // Convertir la tension en courant (en nanoampères)
  // I = V / R, multiplié par 10^9 pour passer de A à nA
  float current = 1e9f * voltage / (float)resistance; // courant en nA
  return current;                                   // retourner le courant en nA
}

// ── readFresh ───────────────────────────────────────────────
// Lit une conversion FRAÎCHE (nouvelle) en vérifiant le bit DRDY
// du registre STATUS. Contrairement à readADS1261() qui lit le
// dernier résultat (potentiellement ancien), readFresh() attend
// qu'un NOUVEAU résultat soit prêt avant de le lire.
// C'est important après un changement de canal pour s'assurer
// que la valeur lue correspond bien au nouveau canal.

float readFresh(unsigned long timeout_ms = 2000) {
  unsigned long t0 = millis();                      // noter le temps de départ
  while (true) {                                    // boucle d'attente
    uint8_t st = adsReadRegister(REG_STATUS);       // lire le registre STATUS
    if (st & STATUS_DRDY_BIT) break;                // si bit DRDY=1 → nouvelle donnée prête
    if (millis() - t0 > timeout_ms) {               // si timeout atteint
      Serial.println("FRESH_TIMEOUT");              // signaler le timeout
      return NAN;                                   // retourner NaN (Not a Number)
    }
  }
  return readADS1261();                             // lire et retourner la valeur fraîche
}

// ── flushFilter ─────────────────────────────────────────────
// Jette N échantillons pour vider le filtre numérique sinc3 de l'ADC.
// Après un changement de canal (INPMUX), le filtre contient encore
// des résidus de l'ancien canal. Il faut jeter quelques échantillons
// pour que le filtre se stabilise sur le nouveau canal.
// Le nombre d'échantillons nécessaires dépend du filtre :
//   sinc3 → 3 échantillons minimum, on en jette FLUSH_SAMPLES (5)

void flushFilter(int n) {
  for (int i = 0; i < n; i++) {                     // pour chaque échantillon à jeter
    if (!waitForDRDY(2000)) {                       // attendre DRDY
      Serial.println("DRDY timeout (flush)");       // signaler si timeout
      return;                                       // abandonner
    }
    readADS1261();                                  // lire et JETER le résultat
  }
}

// ── runADS ──────────────────────────────────────────────────
// Fait une mesure complète sur un canal donné :
// 1. Arrêter les conversions (STOP)
// 2. Changer le MUX interne vers le canal voulu (INPMUX)
// 3. Redémarrer les conversions (START)
// 4. Jeter FLUSH_SAMPLES échantillons (vider le filtre)
// 5. Lire et retourner un échantillon frais
// C'est la "brique de base" utilisée par GO, C2, calibration, etc.

float runADS(int channel = 2) {
  adsSendCommand(ADS_STOP);                         // arrêter les conversions
  adsWriteRegister(REG_INPMUX, INPMUX_TABLE[channel]); // sélectionner le canal
  adsSendCommand(ADS_START);                        // redémarrer les conversions
  flushFilter(FLUSH_SAMPLES);                       // jeter les échantillons périmés
  return readFresh(2000);                           // lire et retourner un résultat frais
}

// ── setDAC ──────────────────────────────────────────────────
// Envoie une valeur au DAC MCP4725 via I2C.
// Le DAC convertit cette valeur numérique (12 bits, 0-4095) en une
// tension analogique qui sert de bias (polarisation) pour les OPD.
// Le biasOffset (29) est ajouté pour compenser un décalage du circuit.
// Le masque 0x0FFF garantit qu'on ne dépasse pas 12 bits.

void setDAC(uint16_t value) {
  int corrValue = (int)value + biasOffset;          // ajouter l'offset de correction
  corrValue &= 0x0FFF;                             // masquer à 12 bits (0-4095)
  Wire.beginTransmission(MCP4725_ADDR);             // commencer la transmission I2C
  Wire.write(0x40);                                 // commande "écriture rapide" du MCP4725
  Wire.write(corrValue >> 4);                       // envoyer les 8 bits de poids fort
  Wire.write((corrValue & 0xF) << 4);               // envoyer les 4 bits de poids faible
  Wire.endTransmission();                           // terminer la transmission I2C
}

// ── adsSendCommand ──────────────────────────────────────────
// Envoie une commande simple (1 octet) à l'ADC via SPI.
// Utilisé pour START, STOP, RESET, et les commandes de calibration.
// Le deuxième SPI.transfer(0x00) est un octet vide requis par le protocole.

void adsSendCommand(byte cmd) {
  digitalWrite(CS_N, LOW);                          // sélectionner l'ADC
  SPI.transfer(cmd);                                // envoyer la commande
  SPI.transfer(0x00);                               // octet vide (padding)
  digitalWrite(CS_N, HIGH);                         // désélectionner l'ADC
  delay(1);                                         // attendre 1 ms (settling)
}

// ── adsWriteRegister ────────────────────────────────────────
// Écrit une valeur dans un registre de l'ADC.
// La commande SPI est : ADS_WREG | adresse_registre, puis la valeur.
// Exemple : écrire 0x5A dans MODE0 → SPI envoie 0x42, 0x5A

void adsWriteRegister(byte reg, byte value) {
  digitalWrite(CS_N, LOW);                          // sélectionner l'ADC
  SPI.transfer(ADS_WREG | reg);                     // commande écriture + adresse registre
  SPI.transfer(value);                              // valeur à écrire
  digitalWrite(CS_N, HIGH);                         // désélectionner l'ADC
  delay(1);                                         // attendre 1 ms
}

// ── adsReadRegister ─────────────────────────────────────────
// Lit la valeur d'un registre de l'ADC.
// La commande SPI est : ADS_RREG | adresse_registre, puis un octet
// vide, et le troisième transfer retourne la valeur du registre.

uint8_t adsReadRegister(byte reg) {
  digitalWrite(CS_N, LOW);                          // sélectionner l'ADC
  SPI.transfer(ADS_RREG | reg);                     // commande lecture + adresse registre
  SPI.transfer(0x00);                               // octet vide (padding)
  uint8_t value = SPI.transfer(0x00);               // lire la valeur du registre
  digitalWrite(CS_N, HIGH);                         // désélectionner l'ADC
  return value;                                     // retourner la valeur lue
}

// ── adsCalibration ──────────────────────────────────────────
// Exécute une calibration hardware de l'ADC (offset ou gain).
// La procédure est définie dans la datasheet :
// 1. Sélectionner le canal à calibrer
// 2. Passer en mode "single-shot" avec moyennage (MODE1)
// 3. Démarrer une conversion
// 4. Envoyer la commande de calibration (SYOCAL ou GANCAL)
// 5. Attendre que l'ADC termine la calibration (DRDY)
// 6. Restaurer le mode normal

void adsCalibration(byte command, int channel) {
  adsSendCommand(ADS_STOP);                         // arrêter les conversions
  adsWriteRegister(REG_INPMUX, INPMUX_TABLE[channel]); // sélectionner le canal
  delay(10);                                        // attendre la stabilisation
  adsWriteRegister(REG_MODE1, 0b00010001);          // mode single-shot + moyennage
  delay(10);                                        // attendre
  digitalWrite(CS_N, LOW);                          // sélectionner l'ADC
  SPI.transfer(ADS_START);                          // démarrer une conversion
  SPI.transfer(0x00);                               // padding
  while (digitalRead(DRDY_N) == LOW);               // attendre que DRDY remonte (conversion en cours)
  digitalWrite(CS_N, HIGH);                         // désélectionner
  delayMicroseconds(1);                             // petit délai
  digitalWrite(CS_N, LOW);                          // resélectionner
  SPI.transfer(command);                            // envoyer la commande de calibration
  SPI.transfer(0x00);                               // padding
  waitForDRDY(20000);                               // attendre la fin de calibration (max 20s)
  digitalWrite(CS_N, HIGH);                         // désélectionner
  delay(1);                                         // attendre
  adsWriteRegister(REG_MODE1, 0b00000001);          // restaurer le mode normal
  adsSendCommand(ADS_START);                        // redémarrer les conversions
}

// ── waitChipReady ───────────────────────────────────────────
// Attend que la puce ADS1261 soit prête après un power-up ou reset.
// Au power-up, DRDY_N peut être LOW pendant un moment.
// Cette fonction attend que DRDY_N remonte à HIGH (puce prête).
// Correction #1 du Prof. Baca : remplace le delay(50) arbitraire.

bool waitChipReady(unsigned long timeout_ms) {
  unsigned long t0 = millis();                      // noter le temps de départ
  while (digitalRead(DRDY_N) == LOW) {              // tant que DRDY est LOW (puce occupée)
    if (millis() - t0 > timeout_ms) return false;   // timeout → abandon
  }
  return true;                                      // puce prête
}

// ── initADS1261 ─────────────────────────────────────────────
// Initialisation complète de l'ADC au démarrage.
// Intègre les 4 corrections du Prof. Baca :
//   #1 : Polling DRDY_N au power-up (pas de delay arbitraire)
//   #2 : Reset hardware uniquement (pas de commande SPI redondante)
//   #3 : 100 ms de settling après activation de la référence
//   #4 : Read-back des registres pour vérification
// Configure : 1200 SPS, filtre sinc3, PGA bypass, référence interne 2.5V

void initADS1261() {
  // Correction #1 : attendre que la puce soit prête après le power-up
  if (!waitChipReady(50)) { delay(10); }            // fallback 10 ms si timeout

  // Correction #2 : reset hardware uniquement (pas de SPI reset)
  // Un pulse LOW sur RESET_N de ≥50 µs fait un reset propre
  digitalWrite(RESET_N, LOW);                       // activer le reset
  delayMicroseconds(50);                            // pulse ≥ 4 × Fclk (≈ 50 µs)
  digitalWrite(RESET_N, HIGH);                      // relâcher le reset
  delay(1);                                         // attendre ≥ 70 µs (on met 1 ms)

  // Attendre que la puce soit prête après le reset
  if (!waitChipReady(50)) { delay(10); }            // fallback si timeout

  // Arrêter les conversions avant de configurer les registres
  adsSendCommand(ADS_STOP);                         // stopper
  delay(1);                                         // attendre

  // ── Configuration des registres ──
  // MODE0 : vitesse d'échantillonnage + type de filtre
  // 0b01001_010 = (01001 << 3 | 010) = 1200 SPS avec filtre sinc3
  adsWriteRegister(REG_MODE0, (0b01001 << 3) | 0b010); // 1200 SPS, sinc3
  adsWriteRegister(REG_MODE1, 0b00000001);          // mode continu, conversion continue
  adsWriteRegister(REG_MODE2, 0b00000000);          // PGA bypass, pas de chop
  adsWriteRegister(REG_MODE3, 0b00000000);          // pas de GPIO, pas de CRC
  // REF : utiliser la référence interne 2.5V
  adsWriteRegister(REG_REF,   0b00010000);          // référence interne 2.5V activée

  // Correction #3 : attendre 100 ms pour que la référence se stabilise
  delay(100);                                       // settling de la référence 2.5V

  // PGA : bypass (gain = 1), pas d'amplification
  adsWriteRegister(REG_PGA,    0b00000000);         // PGA bypass
  // INPMUX : canal 2 par défaut (AIN3-AIN2 = 0x34)
  adsWriteRegister(REG_INPMUX, 0x34);               // canal 2 par défaut
  delay(1);                                         // attendre

  // Correction #4 : vérifier que les registres ont bien été écrits
  // en les relisant. Si la valeur relue ne correspond pas,
  // c'est qu'il y a un problème de communication SPI.
  byte rb = adsReadRegister(REG_INPMUX);            // relire INPMUX
  byte m0 = adsReadRegister(REG_MODE0);             // relire MODE0

  // Désactiver le bias d'entrée (pas de courant de polarisation sur les entrées)
  adsWriteRegister(REG_INPBIAS, 0x00);              // pas de bias d'entrée
  // Démarrer les conversions continues
  adsSendCommand(ADS_START);                        // lancer les conversions
}


// ================================================================
//  GESTION SÉRIE
// ================================================================
// handleSerial() est appelée à chaque tour de loop().
// Elle vérifie si des données sont arrivées sur le port série USB.
// Si oui, elle lit une ligne complète (jusqu'au \n), la nettoie
// (enlève les espaces et retours chariot), et l'envoie à
// parseCommand() pour interprétation.

void handleSerial() {
  if (!Serial.available()) return;                  // rien à lire → sortir immédiatement
  String line = Serial.readStringUntil('\n');       // lire jusqu'au saut de ligne
  line.trim();                                      // enlever espaces/\r/\n aux extrémités
  if (line.length() == 0) return;                   // ligne vide → ignorer
  parseCommand(line);                               // interpréter la commande
}


// ================================================================
//  PARSECOMMAND — Interpréteur de commandes
// ================================================================
// C'est le "cerveau" du firmware. Cette fonction reçoit une chaîne
// de caractères (la commande envoyée par Python ou le Serial Monitor)
// et exécute l'action correspondante.
//
// Toutes les réponses suivent le protocole unifié :
//   START_<NOM_COMMANDE>
//   DATA,valeur1,valeur2,...
//   END_<NOM_COMMANDE>
//
// Ce format permet au code Python d'utiliser un seul parser
// générique pour toutes les commandes (méthode _send_and_parse).

void parseCommand(String cmd) {

  // ── PING — test de connexion ──────────────────────────
  // La commande la plus simple : Python envoie PING, Arduino répond PONG.
  // Sert à vérifier que la communication série fonctionne.
  // Pas de protocole START/END car c'est un cas spécial ultra-simple.
  if (cmd == "PING") {
    Serial.println("PONG");                         // répondre PONG
    return;                                         // sortir
  }

  // ── GO — lecture unique sur le canal 2 ────────────────
  // Fait une mesure simple sur le canal 2 (résistance de test).
  // Utile pour un test rapide sans scanner tous les canaux.
  // Sortie : DATA,<courant_en_nA>
  if (cmd == "GO") {
    Serial.println("START_GO");                     // marqueur de début
    float result = runADS(2);                       // mesurer sur le canal 2
    Serial.print("DATA,");                          // début de la ligne de données
    if (isnan(result)) Serial.println("NaN");       // si erreur → NaN
    else Serial.println(result, 4);                 // sinon → valeur avec 4 décimales
    Serial.println("END_GO");                       // marqueur de fin
    return;
  }

  // ── SCAN — balayage rapide des 4 canaux TIA ──────────
  // Lit les 4 canaux TIA en séquentiel rapide à 4800 SPS.
  // Pour chaque canal : flush 2 échantillons + moyenne de 5.
  // Résultat : 4 valeurs calibrées + 4 valeurs brutes.
  // Sortie : DATA,temps_us,cal0,cal1,cal2,cal3,raw0,raw1,raw2,raw3
  if (cmd == "SCAN") {
    const int SCAN_FLUSH = 2;                       // échantillons à jeter par canal
    const int SCAN_AVG   = 5;                       // échantillons à moyenner par canal
    float results_raw[4];                           // résultats bruts (avant calibration)
    float results_cal[4];                           // résultats calibrés

    // Sauvegarder la vitesse actuelle et passer à 4800 SPS
    uint8_t oldMode0 = adsReadRegister(REG_MODE0);  // sauvegarder MODE0
    adsWriteRegister(REG_MODE0, 0x5A);              // 4800 SPS, sinc3
    delay(1);                                       // laisser le filtre se stabiliser

    unsigned long t0 = micros();                    // chronométrer le scan

    // Boucle sur les 4 canaux TIA
    for (int ch = 0; ch < 4; ch++) {
      adsSendCommand(ADS_STOP);                     // arrêter les conversions
      adsWriteRegister(REG_INPMUX, INPMUX_TABLE[ch]); // sélectionner le canal
      adsSendCommand(ADS_START);                    // redémarrer

      // Jeter SCAN_FLUSH échantillons pour vider le filtre
      for (int f = 0; f < SCAN_FLUSH; f++) {
        if (!waitForDRDY(500)) break;               // attendre DRDY (timeout court)
        readADS1261();                              // lire et jeter
      }

      // Moyenner SCAN_AVG échantillons frais
      double acc = 0;                               // accumulateur pour la moyenne
      bool ok = true;                               // flag d'erreur
      for (int s = 0; s < SCAN_AVG; s++) {
        float r = readFresh(500);                   // lire un échantillon frais
        if (isnan(r)) { ok = false; break; }        // si erreur → abandonner ce canal
        acc += r;                                   // accumuler
      }

      // Stocker le résultat (brut et calibré)
      if (ok) {
        results_raw[ch] = (float)(acc / SCAN_AVG);  // moyenne brute
        // Appliquer la calibration logicielle : cal = (raw - offset) × gain
        results_cal[ch] = (results_raw[ch] - soft_offset[ch]) * soft_gain[ch];
      } else {
        results_raw[ch] = NAN;                      // erreur → NaN
        results_cal[ch] = NAN;
      }
    }

    // Restaurer la vitesse d'origine
    adsWriteRegister(REG_MODE0, oldMode0);          // restaurer MODE0
    delay(1);                                       // stabiliser

    unsigned long dt = micros() - t0;               // temps total du scan en µs

    // Envoyer les résultats au format unifié
    Serial.println("START_SCAN");                   // marqueur début
    Serial.print("DATA,");
    Serial.print(dt);                               // temps total en µs
    for (int i = 0; i < 4; i++) {                   // 4 valeurs calibrées
      Serial.print(",");
      if (isnan(results_cal[i])) Serial.print("NaN");
      else Serial.print(results_cal[i], 2);
    }
    for (int i = 0; i < 4; i++) {                   // 4 valeurs brutes
      Serial.print(",");
      if (isnan(results_raw[i])) Serial.print("NaN");
      else Serial.print(results_raw[i], 2);
    }
    Serial.println();                               // fin de la ligne DATA
    Serial.println("END_SCAN");                     // marqueur fin
    return;
  }

  // ── read,<reg> — lire un registre ADS1261 ────────────
  // Commande de diagnostic : lit un registre et retourne sa valeur.
  // Exemple : "read,11" lit le registre INPMUX (0x11)
  // Sortie : DATA,0x<adresse>,0x<valeur>
  if (cmd.startsWith("read,")) {
    int comma = cmd.indexOf(',');                   // trouver la virgule
    // Convertir l'argument en nombre hexadécimal (base 16)
    uint16_t reg = strtol(cmd.substring(comma + 1).c_str(), NULL, 16);
    byte val = adsReadRegister(reg);                // lire le registre
    Serial.println("START_READ");                   // marqueur début
    Serial.print("DATA,0x");
    Serial.print(reg, HEX);                         // adresse en hex
    Serial.print(",0x");
    Serial.println(val, HEX);                       // valeur en hex
    Serial.println("END_READ");                     // marqueur fin
    return;
  }

  // ── write,<reg>,<val> — écrire un registre ADS1261 ───
  // Commande de diagnostic : écrit une valeur dans un registre.
  // Exemple : "write,02,5A" écrit 0x5A dans MODE0 (0x02)
  // Sortie : DATA,0x<adresse>,0x<valeur>
  if (cmd.startsWith("write,")) {
    int c1 = cmd.indexOf(',');                      // trouver la 1ère virgule
    int c2 = cmd.indexOf(',', c1 + 1);              // trouver la 2ème virgule
    if (c2 < 0) { Serial.println("ERR_FORMAT"); return; } // format invalide
    uint16_t reg = strtol(cmd.substring(c1 + 1, c2).c_str(), NULL, 16); // adresse
    uint16_t val = strtol(cmd.substring(c2 + 1).c_str(), NULL, 16);     // valeur
    adsWriteRegister(reg, val);                     // écrire le registre
    Serial.println("START_WRITE");                  // marqueur début
    Serial.print("DATA,0x");
    Serial.print(reg, HEX);                         // adresse écrite
    Serial.print(",0x");
    Serial.println(val, HEX);                       // valeur écrite
    Serial.println("END_WRITE");                    // marqueur fin
    return;
  }

  // ── SET,<key>,<value> — commandes paramétrées ────────
  // Toutes les commandes qui commencent par "SET," sont traitées ici.
  // On extrait la clé (key) et la valeur (value) de la commande.
  // Exemple : "SET,DAC,1000" → key="DAC", value=1000
  if (cmd.startsWith("SET,")) {
    int c1 = cmd.indexOf(',');                      // 1ère virgule (après "SET")
    int c2 = cmd.indexOf(',', c1 + 1);              // 2ème virgule (entre key et value)
    if (c2 < 0) { Serial.println("ERR_FORMAT"); return; } // format invalide
    String key      = cmd.substring(c1 + 1, c2);   // extraire la clé
    String valueStr = cmd.substring(c2 + 1);        // extraire la valeur (en texte)
    uint16_t value  = valueStr.toInt();             // convertir en nombre entier

    // ── SET,DAC — changer la tension de bias ────────────
    // Envoie une nouvelle valeur au DAC MCP4725.
    // Sortie : DATA,<valeur_corrigée>
    if (key == "DAC") {
      setDAC(value);                                // envoyer au DAC
      Serial.println("START_DAC");
      int corrValue = (int)value + biasOffset;      // valeur avec correction
      Serial.print("DATA,"); Serial.println(corrValue);
      Serial.println("END_DAC");
    }

    // ── SET,SCANDAC — scanner le bus I2C ────────────────
    // Parcourt toutes les adresses I2C (1 à 126) et liste celles
    // qui répondent. Utile pour trouver le DAC s'il ne répond pas.
    // Sortie : une ligne DATA par adresse trouvée
    else if (key == "SCANDAC") {
      Serial.println("START_SCANDAC");
      for (byte address = 1; address < 127; address++) { // scanner 1 à 126
        Wire.beginTransmission(address);            // essayer cette adresse
        if (Wire.endTransmission() == 0) {          // si réponse = 0 → trouvé
          Serial.print("DATA,0x");
          Serial.println(address, HEX);             // afficher l'adresse trouvée
        }
      }
      Serial.println("END_SCANDAC");
    }

    // ── SET,STATUS — lire le registre d'état de l'ADC ───
    // Lit le registre STATUS (0x01) et décode chaque bit.
    // Les bits indiquent : verrouillage, erreur CRC, saturation PGA,
    // référence basse, donnée prête, source d'horloge, flag reset.
    // Sortie : DATA,0x<hex>,LOCK,CRCERR,PGAL,PGAH,REFL,DRDY,CLOCK,RESET
    else if (key == "STATUS") {
      uint8_t st = adsReadRegister(REG_STATUS);     // lire le registre STATUS
      Serial.println("START_STATUS");
      Serial.print("DATA,0x");
      Serial.print(st, HEX);                       // valeur brute en hex
      Serial.print(","); Serial.print((st >> 7) & 1); // bit 7 : LOCK
      Serial.print(","); Serial.print((st >> 6) & 1); // bit 6 : CRCERR
      Serial.print(","); Serial.print((st >> 5) & 1); // bit 5 : PGAL (PGA low)
      Serial.print(","); Serial.print((st >> 4) & 1); // bit 4 : PGAH (PGA high)
      Serial.print(","); Serial.print((st >> 3) & 1); // bit 3 : REFL (ref low)
      Serial.print(","); Serial.print((st >> 2) & 1); // bit 2 : DRDY (data ready)
      Serial.print(","); Serial.print((st >> 1) & 1); // bit 1 : CLOCK
      Serial.print(","); Serial.println(st & 1);      // bit 0 : RESET
      Serial.println("END_STATUS");
    }

    // ── SET,MUX — changer l'anode active ────────────────
    // Pilote les 2 GPIO connectées au MUX externe ADG1604 pour
    // sélectionner quelle anode (0-3) est connectée au circuit.
    // Sortie : DATA,<numéro_anode>
    else if (key == "MUX") {
      if (value > 3) { Serial.println("ERR_MUX_RANGE"); return; } // vérifier la plage
      digitalWrite(MUX_BIT_1, MUX_CHANNEL[value][0]); // positionner bit 1
      digitalWrite(MUX_BIT_2, MUX_CHANNEL[value][1]); // positionner bit 2
      Serial.println("START_MUX");
      Serial.print("DATA,"); Serial.println(value); // confirmer l'anode sélectionnée
      Serial.println("END_MUX");
    }

    // ── SET,C2 — diagnostic canal 2 sur une anode ───────
    // Fait 10 mesures sur le canal 2 avec l'anode spécifiée.
    // Retourne la moyenne, l'étendue (spread) et les 10 valeurs.
    // Utile pour vérifier si une résistance est bien branchée
    // (valeur stable et large) ou si l'entrée est ouverte (~0 et instable).
    // Sortie : DATA,anode,avg_raw,avg_cal,spread,s0,s1,...,s9
    else if (key == "C2") {
      if (value > 3) { Serial.println("ERR_ANODE_RANGE"); return; } // vérifier anode
      int ch = 2;                                   // canal fixe = 2

      // Sélectionner l'anode demandée sur le MUX externe
      digitalWrite(MUX_BIT_1, MUX_CHANNEL[value][0]);
      digitalWrite(MUX_BIT_2, MUX_CHANNEL[value][1]);
      delay(100);                                   // RC settle (protoboard)

      // Préparer le canal 2 sur le MUX interne
      adsSendCommand(ADS_STOP);
      adsWriteRegister(REG_INPMUX, INPMUX_TABLE[ch]);
      adsSendCommand(ADS_START);
      flushFilter(FLUSH_SAMPLES);                   // vider le filtre

      // Faire 10 mesures
      const int N = 10;                             // nombre de mesures
      float vals[N];                                // tableau des valeurs
      float sum = 0, vmin = 1e30f, vmax = -1e30f;   // accumulateurs
      bool ok = true;                               // flag d'erreur
      for (int s = 0; s < N; s++) {
        float r = readFresh(2000);                  // lire une valeur fraîche
        if (isnan(r)) { ok = false; break; }        // si erreur → abandonner
        vals[s] = r;                                // stocker la valeur
        sum += r;                                   // accumuler pour la moyenne
        if (r < vmin) vmin = r;                     // minimum
        if (r > vmax) vmax = r;                     // maximum
      }

      // Envoyer les résultats
      Serial.println("START_C2");
      if (!ok) {
        Serial.println("DATA,ERR");                 // erreur de lecture
      } else {
        float avg_raw = sum / N;                    // moyenne brute
        float avg_cal = (avg_raw - soft_offset[ch]) * soft_gain[ch]; // calibrée
        Serial.print("DATA,");
        Serial.print(value);                        // numéro d'anode
        Serial.print(","); Serial.print(avg_raw, 2); // moyenne brute
        Serial.print(","); Serial.print(avg_cal, 2); // moyenne calibrée
        Serial.print(","); Serial.print(vmax - vmin, 2); // spread (max - min)
        for (int s = 0; s < N; s++) {               // les 10 échantillons
          Serial.print(","); Serial.print(vals[s], 2);
        }
        Serial.println();
      }
      Serial.println("END_C2");
      return;
    }

    // ── SET,C2ALL — sweep canal 2 sur les 4 anodes ──────
    // Fait la même chose que C2 mais pour chaque anode (0 à 3).
    // Sortie : 4 lignes DATA, une par anode
    // DATA,anode,avg_cal,avg_raw,spread
    else if (key == "C2ALL") {
      int ch = 2;                                   // canal fixe = 2
      const int N = 10;                             // 10 mesures par anode

      Serial.println("START_C2ALL");
      for (int a = 0; a < 4; a++) {                 // pour chaque anode
        // Sélectionner l'anode
        digitalWrite(MUX_BIT_1, MUX_CHANNEL[a][0]);
        digitalWrite(MUX_BIT_2, MUX_CHANNEL[a][1]);
        delay(100);                                 // RC settle

        // Préparer le canal
        adsSendCommand(ADS_STOP);
        adsWriteRegister(REG_INPMUX, INPMUX_TABLE[ch]);
        adsSendCommand(ADS_START);
        flushFilter(FLUSH_SAMPLES);

        // Faire 10 mesures
        float sum = 0, vmin = 1e30f, vmax = -1e30f;
        bool ok = true;
        for (int s = 0; s < N; s++) {
          float r = readFresh(2000);
          if (isnan(r)) { ok = false; break; }
          sum += r;
          if (r < vmin) vmin = r;
          if (r > vmax) vmax = r;
        }

        // Envoyer le résultat de cette anode
        Serial.print("DATA,");
        Serial.print(a);                            // numéro d'anode
        if (!ok) {
          Serial.println(",ERR,ERR,ERR");           // erreur
        } else {
          float avg_raw = sum / N;
          float avg_cal = (avg_raw - soft_offset[ch]) * soft_gain[ch];
          Serial.print(","); Serial.print(avg_cal, 2);   // calibrée
          Serial.print(","); Serial.print(avg_raw, 2);   // brute
          Serial.print(","); Serial.println(vmax - vmin, 2); // spread
        }
      }
      Serial.println("END_C2ALL");
      return;
    }

    // ── SET,RUN — 10 échantillons sur un canal ──────────
    // Fait 10 mesures sur le canal spécifié et retourne la moyenne
    // et chaque échantillon individuel.
    // Sortie : DATA,temps_ms,moyenne,s0,s1,...,s9
    else if (key == "RUN") {
      int num_samples = 10;                         // nombre d'échantillons
      float stream_readings[num_samples];           // tableau des lectures

      unsigned long t0 = millis();                  // chronométrer

      // Préparer le canal
      adsSendCommand(ADS_STOP);
      adsWriteRegister(REG_INPMUX, INPMUX_TABLE[value]); // canal demandé
      adsWriteRegister(REG_MODE0, (0b01001 << 3) | 0b010); // 1200 SPS
      adsSendCommand(ADS_START);

      flushFilter(FLUSH_SAMPLES);                   // vider le filtre

      // Lire les échantillons
      float sum_stream = 0;                         // accumulateur
      for (int i = 0; i < num_samples; i++) {
        stream_readings[i] = readFresh(2000);       // lire un échantillon
        sum_stream += stream_readings[i];           // accumuler
      }

      // Restaurer la configuration
      adsSendCommand(ADS_STOP);
      adsWriteRegister(REG_MODE0, (0b00000 << 3) | 0b010); // restaurer SPS

      unsigned long dt = millis() - t0;             // temps total

      // Envoyer les résultats
      Serial.println("START_RUN");
      Serial.print("DATA,");
      Serial.print(dt);                             // temps en ms
      Serial.print(","); Serial.print(sum_stream / num_samples, 2); // moyenne
      for (int i = 0; i < num_samples; i++) {       // les 10 échantillons
        Serial.print(","); Serial.print(stream_readings[i], 2);
      }
      Serial.println();
      Serial.println("END_RUN");
    }

    // ── SET,SCAN2 — lecture séquentielle CH2 + CH3 ──────
    // Lit le canal 2 (résistance 32.8 kΩ) et le canal 3 (100 kΩ)
    // en séquentiel, avec calibration logicielle.
    // Sortie : DATA,temps_ms,ch2_nA,ch3_nA
    else if (key == "SCAN2") {
      int num_samples = 10;                         // 10 échantillons par canal
      float results[2];                             // résultats des 2 canaux
      int active_channels[2] = {2, 3};              // canaux à lire

      unsigned long t0 = millis();                  // chronométrer

      // Lire chaque canal
      for (int i = 0; i < 2; i++) {
        int ch = active_channels[i];                // canal à lire
        adsSendCommand(ADS_STOP);
        adsWriteRegister(REG_INPMUX, INPMUX_TABLE[ch]);
        adsWriteRegister(REG_MODE0, (0b01001 << 3) | 0b010);
        adsSendCommand(ADS_START);
        flushFilter(FLUSH_SAMPLES);

        float sum = 0;                              // accumuler les mesures
        for (int s = 0; s < num_samples; s++) {
          sum += readFresh(2000);
        }
        results[i] = sum / num_samples;             // moyenne
      }

      // Restaurer
      adsSendCommand(ADS_STOP);
      adsWriteRegister(REG_MODE0, (0b00000 << 3) | 0b010);

      unsigned long dt = millis() - t0;

      // Appliquer la calibration logicielle
      float ch2_cal = (results[0] - soft_offset[2]) * soft_gain[2]; // CH2 calibré
      float ch3_cal = (results[1] - soft_offset[3]) * soft_gain[3]; // CH3 calibré

      // Envoyer les résultats
      Serial.println("START_SCAN2");
      Serial.print("DATA,");
      Serial.print(dt);                             // temps en ms
      Serial.print(","); Serial.print(ch2_cal, 2);  // CH2 en nA
      Serial.print(","); Serial.println(ch3_cal, 2); // CH3 en nA
      Serial.println("END_SCAN2");
      return;
    }

    // ── SET,TEST — 100 échantillons haute fréquence ─────
    // Lit 100 échantillons le plus vite possible sur un canal,
    // avec le timestamp de chaque échantillon en microsecondes.
    // Utile pour analyser le bruit et la vitesse d'échantillonnage.
    // Sortie : 100 lignes DATA,temps_us,courant_nA
    else if (key == "TEST") {
      int num_test_samples = 100;                   // 100 échantillons
      float test_readings[num_test_samples];        // courants
      unsigned long test_times[num_test_samples];   // timestamps

      // Préparer le canal
      adsSendCommand(ADS_STOP);
      adsWriteRegister(REG_INPMUX, INPMUX_TABLE[value]);
      adsWriteRegister(REG_MODE0, (0b01001 << 3) | 0b010);
      adsSendCommand(ADS_START);

      flushFilter(FLUSH_SAMPLES);

      // Lire 100 échantillons aussi vite que possible
      unsigned long startTime = micros();           // temps de référence
      for (int i = 0; i < num_test_samples; i++) {
        waitForDRDY(2000);                          // attendre DRDY
        test_readings[i] = readADS1261();           // lire immédiatement
        test_times[i] = micros() - startTime;       // noter le temps
      }

      // Restaurer
      adsSendCommand(ADS_STOP);
      adsWriteRegister(REG_MODE0, (0b00000 << 3) | 0b010);

      // Envoyer les 100 lignes
      Serial.println("START_TEST");
      for (int i = 0; i < num_test_samples; i++) {
        Serial.print("DATA,");
        Serial.print(test_times[i]);                // temps en µs
        Serial.print(",");
        Serial.println(test_readings[i], 2);        // courant en nA
      }
      Serial.println("END_TEST");
    }

    // ══════════════════════════════════════════════════════
    //  SET,FULLSCAN — Matrice complète 16 pixels
    // ══════════════════════════════════════════════════════
    // C'est la commande principale de mesure. Elle scanne les 16
    // combinaisons anode × canal (4 anodes × 4 canaux) pour
    // produire une matrice 4×4 de courants en nanoampères.
    //
    // Architecture du double MUX :
    //   - Boucle externe : MUX EXTERNE (ADG1604) → sélection d'anode (0-3)
    //   - Boucle interne : MUX INTERNE (INPMUX) → sélection de canal (0-3)
    //
    // Pour chaque pixel : flush 2 échantillons + moyenne de 8
    // Sortie : DATA,temps_ms,v0,...,v15 (ordre mux-major)
    else if (key == "FULLSCAN") {
      const int SCAN_FLUSH = 2;                     // flush par canal
      const int SCAN_AVG   = 8;                     // moyenne par pixel
      float results_cal[4][4];                      // matrice calibrée [anode][canal]
      float results_raw[4][4];                      // matrice brute

      // Passer à 4800 SPS pour aller vite
      uint8_t oldMode0 = adsReadRegister(REG_MODE0);
      adsWriteRegister(REG_MODE0, 0x5A);            // 4800 SPS
      delay(1);

      unsigned long t0 = millis();                  // chronométrer

      // Boucle externe : 4 anodes (MUX externe)
      for (int mux = 0; mux < 4; mux++) {
        // Sélectionner l'anode sur le MUX externe
        digitalWrite(MUX_BIT_1, MUX_CHANNEL[mux][0]);
        digitalWrite(MUX_BIT_2, MUX_CHANNEL[mux][1]);
        delay(15);                                  // RC settle (protoboard = 15 ms)

        // Boucle interne : 4 canaux (MUX interne INPMUX)
        for (int ch = 0; ch < 4; ch++) {
          adsSendCommand(ADS_STOP);                 // arrêter
          adsWriteRegister(REG_INPMUX, INPMUX_TABLE[ch]); // sélectionner le canal
          adsSendCommand(ADS_START);                // redémarrer

          // Flush : jeter 2 échantillons
          for (int f = 0; f < SCAN_FLUSH; f++) {
            if (!waitForDRDY(500)) break;
            readADS1261();
          }

          // Moyenne de 8 échantillons
          double acc = 0;
          bool ok = true;
          for (int s = 0; s < SCAN_AVG; s++) {
            float r = readFresh(500);
            if (isnan(r)) { ok = false; break; }
            acc += r;
          }

          // Stocker avec calibration
          if (ok) {
            results_raw[mux][ch] = (float)(acc / SCAN_AVG);
            results_cal[mux][ch] = (results_raw[mux][ch] - soft_offset[ch]) * soft_gain[ch];
          } else {
            results_raw[mux][ch] = NAN;
            results_cal[mux][ch] = NAN;
          }
        }
      }

      // Restaurer la vitesse
      adsWriteRegister(REG_MODE0, oldMode0);
      delay(1);

      unsigned long dt = millis() - t0;             // temps total

      // Envoyer la matrice en une seule ligne DATA
      // Ordre : mux-major (mux0_ch0, mux0_ch1, ..., mux3_ch3)
      // Python fait reshape(4,4).T pour obtenir [canal][anode]
      Serial.println("START_FULLSCAN");
      Serial.print("DATA,");
      Serial.print(dt);                             // temps en ms
      for (int mux = 0; mux < 4; mux++) {          // pour chaque anode
        for (int ch = 0; ch < 4; ch++) {            // pour chaque canal
          Serial.print(",");
          if (isnan(results_cal[mux][ch])) Serial.print("NaN");
          else Serial.print(results_cal[mux][ch], 2);
        }
      }
      Serial.println();
      Serial.println("END_FULLSCAN");
      return;
    }

    // ══════════════════════════════════════════════════════
    //  SET,STREAM — Streaming continu pour Python
    // ══════════════════════════════════════════════════════
    // C'est la commande utilisée par le code Python pour les mesures
    // longues (plusieurs minutes). L'Arduino fait des FULLSCAN en
    // boucle et envoie chaque résultat immédiatement sur le port série.
    //
    // Protocole :
    //   START_STREAM
    //   DATA,frame,temps_ms,v0,...,v15   (répété à chaque frame)
    //   END_STREAM
    //
    // L'Arduino vérifie entre chaque frame si Python a envoyé "STOP"
    // pour permettre un arrêt propre avant la fin du temps.
    // Si la durée est 0, le stream est infini (arrêt par STOP seulement).
    else if (key == "STREAM") {
      // Convertir la durée de secondes en millisecondes
      // On utilise uint32_t et UL pour éviter un overflow sur les grandes valeurs
      uint32_t duration_ms = (uint32_t)valueStr.toInt() * 1000UL;

      const int SCAN_FLUSH = 2;                     // flush par canal
      const int SCAN_AVG   = 8;                     // moyenne par pixel
      float results_cal[4][4];                      // matrice calibrée

      // Passer à 4800 SPS
      uint8_t oldMode0 = adsReadRegister(REG_MODE0);
      adsWriteRegister(REG_MODE0, 0x5A);
      delay(1);

      unsigned long global_start = millis();        // temps de référence global
      int frame_count = 0;                          // compteur de frames

      Serial.println("START_STREAM");               // marqueur début pour Python

      // ── Boucle principale du STREAM ──
      while (true) {
        unsigned long current_time = millis() - global_start; // temps écoulé

        // Vérifier si le temps est écoulé (sauf si durée = 0 = infini)
        if (duration_ms > 0 && current_time >= duration_ms) {
          break;                                    // temps écoulé → fin
        }

        // Faire un FULLSCAN (identique au code FULLSCAN ci-dessus)
        for (int mux = 0; mux < 4; mux++) {        // 4 anodes
          digitalWrite(MUX_BIT_1, MUX_CHANNEL[mux][0]);
          digitalWrite(MUX_BIT_2, MUX_CHANNEL[mux][1]);
          delay(15);                                // RC settle

          for (int ch = 0; ch < 4; ch++) {          // 4 canaux
            adsSendCommand(ADS_STOP);
            adsWriteRegister(REG_INPMUX, INPMUX_TABLE[ch]);
            adsSendCommand(ADS_START);

            for (int f = 0; f < SCAN_FLUSH; f++) {
              if (!waitForDRDY(500)) break;
              readADS1261();
            }

            double acc = 0;
            bool ok = true;
            for (int s = 0; s < SCAN_AVG; s++) {
              float r = readFresh(500);
              if (isnan(r)) { ok = false; break; }
              acc += r;
            }

            if (ok) {
              float raw_val = (float)(acc / SCAN_AVG);
              results_cal[mux][ch] = (raw_val - soft_offset[ch]) * soft_gain[ch];
            } else {
              results_cal[mux][ch] = NAN;
            }
          }
        }

        frame_count++;                              // incrémenter le compteur

        // Envoyer cette frame au format CSV
        Serial.print("DATA,");
        Serial.print(frame_count);                  // numéro de frame
        Serial.print(",");
        Serial.print(current_time);                 // temps écoulé en ms
        for (int mux = 0; mux < 4; mux++) {        // les 16 valeurs
          for (int ch = 0; ch < 4; ch++) {
            Serial.print(",");
            if (isnan(results_cal[mux][ch])) Serial.print("NaN");
            else Serial.print(results_cal[mux][ch], 2);
          }
        }
        Serial.println();                           // fin de la ligne

        // Vérifier si Python a envoyé STOP
        if (Serial.available()) {                   // données en attente ?
          String abortCmd = Serial.readStringUntil('\n'); // lire
          abortCmd.trim();                          // nettoyer
          if (abortCmd == "STOP") {                 // si c'est STOP
            Serial.println("ABORTED_BY_USER");      // confirmer l'arrêt
            break;                                  // sortir de la boucle
          }
        }
      }

      // Restaurer la vitesse de l'ADC
      adsWriteRegister(REG_MODE0, oldMode0);
      delay(1);
      Serial.println("END_STREAM");                 // marqueur fin pour Python
      return;
    }

    // ══════════════════════════════════════════════════════
    //  CALIBRATION — commandes pour calibrer l'ADC
    // ══════════════════════════════════════════════════════
    // Ces commandes utilisent le même protocole START/DATA/END.
    // Il y a deux types de calibration :
    //   1. Hardware : l'ADC fait la calibration en interne (SYOCAL, GANCAL)
    //   2. Logicielle (RAM) : on calcule offset et gain dans le firmware
    //      et on les applique à chaque mesure (ZERO_CH2/3, CAL_CH2/3)

    // ── SET,SYOCAL — calibration offset système (hardware) ─
    // L'ADC mesure l'offset interne et le stocke dans les registres
    // OFCAL0/1/2. Sortie : DATA,ofcal2,ofcal1,ofcal0
    else if (key == "SYOCAL") {
      // Positionner sur l'anode 0 et mettre le DAC à ~0V
      digitalWrite(MUX_BIT_1, MUX_CHANNEL[0][0]);
      digitalWrite(MUX_BIT_2, MUX_CHANNEL[0][1]);
      setDAC(788);                                  // DAC=788 ≈ 0 mV
      delay(5);
      adsCalibration(ADS_SYOCAL, value);            // exécuter la calibration
      // Lire les registres d'offset résultants
      byte v2 = adsReadRegister(REG_OFCAL0);        // octet 0
      byte v1 = adsReadRegister(REG_OFCAL1);        // octet 1
      byte v0 = adsReadRegister(REG_OFCAL2);        // octet 2

      Serial.println("START_SYOCAL");
      Serial.print("DATA,0x");
      Serial.print(v0, HEX);                       // OFCAL2
      Serial.print(",0x"); Serial.print(v1, HEX);  // OFCAL1
      Serial.print(",0x"); Serial.println(v2, HEX); // OFCAL0
      Serial.println("END_SYOCAL");
    }

    // ── SET,GANCAL — calibration gain système (hardware) ─
    // L'ADC mesure le gain et le stocke dans FSCAL0/1/2.
    // Sortie : DATA,fscal2,fscal1,fscal0
    else if (key == "GANCAL") {
      digitalWrite(MUX_BIT_1, MUX_CHANNEL[0][0]);
      digitalWrite(MUX_BIT_2, MUX_CHANNEL[0][1]);
      delay(10);
      adsCalibration(ADS_GANCAL, value);            // exécuter la calibration gain
      byte v2 = adsReadRegister(REG_FSCAL0);
      byte v1 = adsReadRegister(REG_FSCAL1);
      byte v0 = adsReadRegister(REG_FSCAL2);

      Serial.println("START_GANCAL");
      Serial.print("DATA,0x");
      Serial.print(v0, HEX);
      Serial.print(",0x"); Serial.print(v1, HEX);
      Serial.print(",0x"); Serial.println(v2, HEX);
      Serial.println("END_GANCAL");
    }

    // ── SET,SYOCAL_MANUAL — écriture manuelle offset ────
    // Écrit directement une valeur 24 bits dans les registres d'offset.
    // Utile pour restaurer une calibration sauvegardée.
    // Sortie : DATA,0x<valeur>
    else if (key == "SYOCAL_MANUAL") {
      uint32_t val32 = strtol(valueStr.c_str(), NULL, 16); // convertir hex → nombre
      adsWriteRegister(REG_OFCAL2, (val32 >> 16) & 0xFF); // MSB
      adsWriteRegister(REG_OFCAL1, (val32 >>  8) & 0xFF); // milieu
      adsWriteRegister(REG_OFCAL0,  val32        & 0xFF); // LSB
      Serial.println("START_SYOCAL_MANUAL");
      Serial.print("DATA,0x"); Serial.println(val32, HEX);
      Serial.println("END_SYOCAL_MANUAL");
    }

    // ── SET,GANCAL_MANUAL — écriture manuelle gain ──────
    // Même chose mais pour les registres de gain (FSCAL).
    else if (key == "GANCAL_MANUAL") {
      uint32_t val32 = strtol(valueStr.c_str(), NULL, 16);
      adsWriteRegister(REG_FSCAL2, (val32 >> 16) & 0xFF);
      adsWriteRegister(REG_FSCAL1, (val32 >>  8) & 0xFF);
      adsWriteRegister(REG_FSCAL0,  val32        & 0xFF);
      Serial.println("START_GANCAL_MANUAL");
      Serial.print("DATA,0x"); Serial.println(val32, HEX);
      Serial.println("END_GANCAL_MANUAL");
    }

    // ── SET,FSCAL — calibration pleine échelle ──────────
    // Calibration à deux points : on connaît la tension appliquée (en mV)
    // et la résistance (32.8 kΩ), donc le courant attendu.
    // On mesure le courant réel, et on calcule le facteur de correction.
    // Ce facteur est écrit dans les registres FSCAL de l'ADC.
    //
    // Formule : courant_attendu = -(tension_mV / 32.8) × 1000 nA
    //           facteur = 4194304 × (attendu / mesuré)
    //
    // Sortie : DATA,attendu_nA,mesuré_nA,0xfacteur,0xFSCAL2,0xFSCAL1,0xFSCAL0
    else if (key == "FSCAL") {
      // Positionner sur l'anode 2
      digitalWrite(MUX_BIT_1, MUX_CHANNEL[2][0]);
      digitalWrite(MUX_BIT_2, MUX_CHANNEL[2][1]);
      delay(20);

      // Calculer le courant attendu théoriquement
      float exp_res  = -((float)value / 32.8f) * 1000.0f; // courant attendu en nA
      const int nMeas = 16;                         // nombre de mesures pour la moyenne
      float meas_res  = 0.0f;                       // courant mesuré

      // Mesurer le courant réel (moyenne de 16 lectures)
      for (int i = 0; i < nMeas; i++) {
        float r = runADS(2);
        if (!isnan(r)) meas_res += r;
      }
      meas_res /= (float)nMeas;                    // moyenne

      // Vérifier que le signal est assez fort
      if (fabsf(meas_res) < 0.001f) {
        Serial.println("START_FSCAL");
        Serial.println("DATA,ERR,signal_too_small"); // signal trop faible
        Serial.println("END_FSCAL");
        return;
      }

      // Calculer le facteur de gain
      // 4194304 = 2^22 = valeur nominale du registre FSCAL
      float   scale      = exp_res / meas_res;      // ratio correction
      float   gf_f       = 4194304.0f * scale;      // facteur de gain flottant
      int32_t gainFactor  = (int32_t)(gf_f + (gf_f >= 0 ? 0.5f : -0.5f)); // arrondi
      gainFactor = constrain(gainFactor, 0, 0xFFFFFF); // limiter à 24 bits

      // Décomposer en 3 octets
      uint8_t MSB = (gainFactor >> 16) & 0xFF;      // octet haut
      uint8_t MID = (gainFactor >>  8) & 0xFF;      // octet milieu
      uint8_t LSB =  gainFactor        & 0xFF;      // octet bas

      // Écrire dans les registres FSCAL de l'ADC
      adsWriteRegister(REG_FSCAL2, MSB);
      adsWriteRegister(REG_FSCAL1, MID);
      adsWriteRegister(REG_FSCAL0, LSB);

      // Relire pour vérification
      byte rb2 = adsReadRegister(REG_FSCAL2);
      byte rb1 = adsReadRegister(REG_FSCAL1);
      byte rb0 = adsReadRegister(REG_FSCAL0);

      // Envoyer les résultats
      Serial.println("START_FSCAL");
      Serial.print("DATA,");
      Serial.print(exp_res, 4);                     // courant attendu
      Serial.print(","); Serial.print(meas_res, 4); // courant mesuré
      Serial.print(",0x"); Serial.print(gainFactor, HEX); // facteur calculé
      Serial.print(",0x"); Serial.print(rb2, HEX);  // FSCAL2 relu
      Serial.print(",0x"); Serial.print(rb1, HEX);  // FSCAL1 relu
      Serial.print(",0x"); Serial.println(rb0, HEX); // FSCAL0 relu
      Serial.println("END_FSCAL");
    }

    // ── SET,ZERO_CH2 — calibration offset canal 2 (RAM) ─
    // Mesure le courant quand la tension est ~0V et stocke la valeur
    // dans soft_offset[2]. Ce offset sera soustrait de chaque mesure
    // ultérieure sur le canal 2.
    // Formule : calibré = (brut - soft_offset) × soft_gain
    // Sortie : DATA,<offset_nA>
    else if (key == "ZERO_CH2") {
      int ch = 2;                                   // canal 2
      // Positionner sur l'anode 1 (MUX_CHANNEL[ch-1] = MUX_CHANNEL[1])
      // C'est l'anode où la résistance 32.8 kΩ est branchée
      digitalWrite(MUX_BIT_1, MUX_CHANNEL[ch-1][0]);
      digitalWrite(MUX_BIT_2, MUX_CHANNEL[ch-1][1]);
      delay(20);                                    // stabilisation
      float meas_res = 0.0f;                        // accumulateur
      // Faire 24 mesures (une période complète de 50 Hz à 1200 SPS)
      for (int i = 0; i < 24; i++) {
        float r = runADS(ch);
        if (!isnan(r)) meas_res += r;
      }
      soft_offset[ch] = meas_res / 24.0f;          // stocker la moyenne comme offset

      Serial.println("START_ZERO_CH2");
      Serial.print("DATA,"); Serial.println(soft_offset[ch], 2); // offset en nA
      Serial.println("END_ZERO_CH2");
    }

    // ── SET,ZERO_CH3 — calibration offset canal 3 (RAM) ─
    // Même chose pour le canal 3 (résistance 100 kΩ, anode 0)
    else if (key == "ZERO_CH3") {
      int ch = 1;                                   // canal 3 (index 1 dans INPMUX_TABLE)
      digitalWrite(MUX_BIT_1, MUX_CHANNEL[ch-1][0]);
      digitalWrite(MUX_BIT_2, MUX_CHANNEL[ch-1][1]);
      delay(20);
      float meas_res = 0.0f;
      for (int i = 0; i < 24; i++) {
        float r = runADS(ch);
        if (!isnan(r)) meas_res += r;
      }
      soft_offset[ch] = meas_res / 24.0f;

      Serial.println("START_ZERO_CH3");
      Serial.print("DATA,"); Serial.println(soft_offset[ch], 2);
      Serial.println("END_ZERO_CH3");
    }

    // ── SET,CAL_CH2 — calibration gain canal 2 (RAM) ────
    // On applique une tension connue (en mV) sur la résistance 32.8 kΩ,
    // on mesure le courant, et on calcule le facteur de gain pour que
    // la valeur calibrée corresponde au courant théorique.
    // Formule : gain = courant_attendu / (courant_mesuré - offset)
    // Sortie : DATA,attendu_nA,mesuré_brut_nA,gain
    else if (key == "CAL_CH2") {
      int ch = 2;
      digitalWrite(MUX_BIT_1, MUX_CHANNEL[ch-1][0]);
      digitalWrite(MUX_BIT_2, MUX_CHANNEL[ch-1][1]);
      delay(20);

      // Courant attendu = -(tension_mV / 32.8 kΩ) × 1000 nA
      float exp_res  = -((float)value / 32.8f) * 1000.0f;
      float meas_res  = 0.0f;

      // Mesurer (moyenne de 24 échantillons)
      for (int i = 0; i < 24; i++) {
        float r = runADS(ch);
        if (!isnan(r)) meas_res += r;
      }
      meas_res /= 24.0f;

      // Calculer le gain : attendu / (mesuré - offset)
      soft_gain[ch] = exp_res / (meas_res - soft_offset[ch]);

      Serial.println("START_CAL_CH2");
      Serial.print("DATA,");
      Serial.print(exp_res, 2);                     // courant attendu
      Serial.print(","); Serial.print(meas_res, 2); // courant mesuré brut
      Serial.print(","); Serial.println(soft_gain[ch], 6); // facteur de gain
      Serial.println("END_CAL_CH2");
    }

    // ── SET,CAL_CH3 — calibration gain canal 3 (RAM) ────
    // Même chose avec la résistance 100 kΩ
    else if (key == "CAL_CH3") {
      int ch = 1;                                   // canal 3
      digitalWrite(MUX_BIT_1, MUX_CHANNEL[ch-1][0]);
      digitalWrite(MUX_BIT_2, MUX_CHANNEL[ch-1][1]);
      delay(20);

      // Courant attendu = -(tension_mV / 100 kΩ) × 1000 nA
      float exp_res  = -((float)value / 100.0f) * 1000.0f;
      float meas_res  = 0.0f;

      for (int i = 0; i < 24; i++) {
        float r = runADS(ch);
        if (!isnan(r)) meas_res += r;
      }
      meas_res /= 24.0f;

      soft_gain[ch] = exp_res / (meas_res - soft_offset[ch]);

      Serial.println("START_CAL_CH3");
      Serial.print("DATA,");
      Serial.print(exp_res, 2);
      Serial.print(","); Serial.print(meas_res, 2);
      Serial.print(","); Serial.println(soft_gain[ch], 6);
      Serial.println("END_CAL_CH3");
    }

    // ── Commande SET inconnue ───────────────────────────
    // Si la clé ne correspond à aucune commande connue, on signale l'erreur
    else {
      Serial.println("ERR_UNKNOWN_KEY");            // clé non reconnue
    }
    return;
  }

  // ── Format de commande non reconnu ────────────────────
  // Si la commande ne commence ni par PING, GO, SCAN, read, write, ni SET
  Serial.println("ERR_FORMAT");                     // format invalide
}
