#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <mutex>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <BLE2902.h>

// =====================================================================
//  MISSION SPATIALE - ESP32 (simulation + tableau de bord physique)
//  Test sans le Raspberry Pi : on démarre/abandonne avec le moniteur série
//    s = démarrer une mission     a = abandonner la mission
// =====================================================================

// ---------- Broches ----------
const int PIN_BOUTON = 27;        // propulseurs (appuyé = LOW)
const int PIN_POT = 34;           // potentiomètre : luminosité des LED
const int LED_VERTE = 18;
const int LED_ROUGE = 19;
const int LED_JAUNE_GAUCHE = 16;
const int LED_JAUNE_DROITE = 17;
const int PIN_BUZZER = 26;
const int PIN_DATA = 23;          // 74HC595 (afficheur 7 segments)
const int PIN_CLOCK = 4;
const int PIN_LATCH = 13;

const int MPU_ADDR = 0x68;
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ---------- États de la mission ----------
enum Etat { PRETE = 0, EN_COURS = 1, SUCCES = 2, ECHEC = 3, ABANDON = 4 };

// ---------- Paramètres de la simulation ----------
const float DT = 0.05f;           // 50 ms
const float X_MAX = 100.0f;       // zone d'opération : 0 à 100
const float Y_MAX = 150.0f;       // plafond
const float CONSOMMATION = 10.0f; // carburant par seconde de poussée
const float ZONE_CIBLE = 5.0f;    // "centré" sur la cible si l'écart <= 5

struct Config {
  float g = 3.7f;
  float vMaxHaut = 10.0f;
  float vMaxBas = 15.0f;
  float vMaxLat = 10.0f;
  float carburant = 100.0f;
  float hauteur = 100.0f;
  float seuil = 3.0f;
  float ralentissement = 1.0f;    // ralentissement horizontal (m/s par seconde)
};

struct Mission {
  int etat = PRETE;
  float x = 50.0f;
  float y = 0.0f;
  float vx = 0.0f;
  float vy = 0.0f;
  float carburant = 0.0f;
  float cible = 50.0f;
  float score = 0.0f;
  float roll = 0.0f;
  bool poussee = false;
};

Config config;
Mission mission;
std::mutex verrou;                // protège config et mission

// =====================================================================
//  AFFICHEUR 7 SEGMENTS (3461BS) : 1 x 74HC595 + 3 transistors PNP
// =====================================================================
// bases des transistors PNP (LOW = chiffre allumé)
const int PIN_CHIFFRE[3] = {32, 33, 25};
const int NB_CHIFFRES = 3;

// true : anode commune (3461BS). Si tout est inversé, essaie false.
const bool ANODE_COMMUNE = true;

// segments : bit 0 = a, bit 1 = b, ... bit 6 = g (1 = segment allumé)
const byte CHIFFRES[10] = {
  0b00111111,  // 0
  0b00000110,  // 1
  0b01011011,  // 2
  0b01001111,  // 3
  0b01100110,  // 4
  0b01101101,  // 5
  0b01111101,  // 6
  0b00000111,  // 7
  0b01111111,  // 8
  0b01101111   // 9
};

// quelques lettres
const byte SEG_VIDE = 0b00000000;
const byte SEG_TIRET = 0b01000000;   // -
const byte SEG_L = 0b00111000;       // L : la cible est à gauche
const byte SEG_R = 0b01010000;       // r : la cible est à droite
const byte SEG_O = 0b01011100;       // o : on est centré sur la cible
const byte SEG_S = 0b01101101;       // S : succès
const byte SEG_E = 0b01111001;       // E : échec
const byte SEG_A = 0b01110111;       // A : abandon
const byte SEG_B = 0b01111100;       // b : abandon

// ce que l'afficheur montre (écrit par la simulation, lu par la tâche afficheur)
volatile byte affichage[3] = {SEG_TIRET, SEG_TIRET, SEG_TIRET};

// luminosité de l'afficheur : 10 (faible) à 255 (maximum), réglée par le potentiomètre
volatile int luminositeAfficheur = 255;

void envoyerSegments(byte segments) {
  // anode commune : un segment s'allume quand la sortie de la puce est LOW
  byte sortie = ANODE_COMMUNE ? ~segments : segments;
  digitalWrite(PIN_LATCH, LOW);
  shiftOut(PIN_DATA, PIN_CLOCK, MSBFIRST, sortie);
  digitalWrite(PIN_LATCH, HIGH);
}

void eteindreChiffres() {
  for (int i = 0; i < NB_CHIFFRES; i++) {
    digitalWrite(PIN_CHIFFRE[i], HIGH);   // PNP : HIGH = éteint
  }
}

// Tâche FreeRTOS : rafraîchit l'afficheur en continu (un chiffre à la fois)
void TacheAfficheur(void* parametre) {
  for (;;) {
    for (int i = 0; i < NB_CHIFFRES; i++) {
      eteindreChiffres();
      envoyerSegments(affichage[i]);

      // plus le chiffre reste allumé longtemps, plus il est lumineux
      int tempsAllume = map(luminositeAfficheur, 10, 255, 150, 2500);   // en microsecondes
      digitalWrite(PIN_CHIFFRE[i], LOW);  // PNP : LOW = allumé
      delayMicroseconds(tempsAllume);
      eteindreChiffres();
      delayMicroseconds(2500 - tempsAllume);   // le reste du temps : éteint
    }
    eteindreChiffres();
    vTaskDelay(1);                        // laisse respirer le processeur
  }
}

// choisit ce que l'afficheur montre selon l'état de la mission
//   en cours : écart signé avec la cible (ex : -12, 0, 7)
//              négatif = le vaisseau est à gauche de la cible
//              positif = le vaisseau est à droite de la cible
//              0       = pile sur la cible
//   succès   : S + score          échec : Err
//   prête    : ---                abandon : Ab
void majAfficheur(const Mission& m) {
  byte a = SEG_TIRET;
  byte b = SEG_TIRET;
  byte c = SEG_TIRET;

  if (m.etat == EN_COURS) {
    float ecart = m.x - m.cible;          // négatif = à gauche de la cible
    int d = (int)(fabs(ecart) + 0.5f);    // valeur sans le signe, arrondie
    d = constrain(d, 0, 99);

    a = (ecart < 0 && d > 0) ? SEG_TIRET : SEG_VIDE;   // le signe moins
    b = (d >= 10) ? CHIFFRES[d / 10] : SEG_VIDE;
    c = CHIFFRES[d % 10];
  } else if (m.etat == SUCCES) {
    int d = (int)(m.score + 0.5f);
    d = constrain(d, 0, 99);

    a = SEG_S;
    b = (d >= 10) ? CHIFFRES[d / 10] : SEG_VIDE;
    c = CHIFFRES[d % 10];
  } else if (m.etat == ECHEC) {
    a = SEG_E;
    b = SEG_R;
    c = SEG_R;
  } else if (m.etat == ABANDON) {
    a = SEG_A;
    b = SEG_B;
    c = SEG_VIDE;
  }

  affichage[0] = a;
  affichage[1] = b;
  affichage[2] = c;
}

// =====================================================================
//  CAPTEURS
// =====================================================================
// si gauche/droite sont inversés, mets true
const bool INVERSER_ANGLE = false;
// si pencher à gauche/droite ne change pas l'angle, mets true (utilise l'autre axe de la MPU)
const bool AUTRE_AXE = false;

float lireRoll() {
  static float dernierRoll = 0.0f;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 6, true);

  if (Wire.available() >= 6) {
    int16_t rawAccX = Wire.read() << 8 | Wire.read();
    int16_t rawAccY = Wire.read() << 8 | Wire.read();
    int16_t rawAccZ = Wire.read() << 8 | Wire.read();
    float accX = rawAccX / 16384.0f;
    float accY = rawAccY / 16384.0f;
    float accZ = rawAccZ / 16384.0f;

    float angle;
    if (AUTRE_AXE) {
      angle = atan2(accX, accZ) * 180.0f / PI;
    } else {
      angle = atan2(accY, accZ) * 180.0f / PI;
    }
    if (INVERSER_ANGLE) {
      angle = -angle;
    }
    dernierRoll = angle;
  }
  return dernierRoll;
}

int lirePot() {
  long somme = 0;
  for (int i = 0; i < 8; i++) {
    somme += analogRead(PIN_POT);
  }
  return somme / 8;
}

// =====================================================================
//  SIMULATION
// =====================================================================
void avancerSimulation(const Config& c, Mission& m, float roll, bool bouton) {
  roll = constrain(roll, -90.0f, 90.0f);
  float angle = roll * PI / 180.0f;
  m.roll = roll;

  bool pousse = bouton && m.carburant > 0;
  m.poussee = pousse;

  float ax = 0.0f;
  float ay = -c.g;

  if (pousse) {
    float poussee = 2.0f * c.g;           // poussée = 2 x la gravité
    ax = poussee * sin(angle);            // composante horizontale
    ay += poussee * cos(angle);           // composante verticale
    m.carburant -= CONSOMMATION * DT;
    if (m.carburant < 0) m.carburant = 0;
  }

  m.vx += ax * DT;
  m.vy += ay * DT;

  // la vitesse horizontale tend vers 0 (sans changer de signe)
  float freinage = c.ralentissement * DT;
  if (m.vx > 0) {
    m.vx -= freinage;
    if (m.vx < 0) m.vx = 0;
  } else if (m.vx < 0) {
    m.vx += freinage;
    if (m.vx > 0) m.vx = 0;
  }

  // vitesses maximales
  m.vx = constrain(m.vx, -c.vMaxLat, c.vMaxLat);
  m.vy = constrain(m.vy, -c.vMaxBas, c.vMaxHaut);

  m.x += m.vx * DT;
  m.y += m.vy * DT;

  // limites de la zone
  if (m.x < 0 || m.x > X_MAX || m.y > Y_MAX) {
    m.etat = ECHEC;
    return;
  }

  // contact avec le sol
  if (m.y <= 0) {
    m.y = 0;
    if (fabs(m.vy) <= c.seuil && fabs(m.vx) <= c.seuil) {
      m.etat = SUCCES;
      m.score = fabs(m.x - m.cible);      // distance à la cible : plus bas = mieux
    } else {
      m.etat = ECHEC;
    }
  }
}

void demarrerMission() {
  std::lock_guard<std::mutex> v(verrou);
  if (mission.etat == EN_COURS) {
    Serial.println("Mission deja en cours (s ignore)");
    return;
  }
  mission.etat = EN_COURS;
  mission.x = X_MAX / 2;
  mission.y = config.hauteur;
  mission.vx = 0;
  mission.vy = 0;
  mission.carburant = config.carburant;
  mission.cible = random(30, 71);
  mission.score = 0;
  Serial.print("Mission demarree, cible = ");
  Serial.println(mission.cible);
}

void abandonnerMission() {
  std::lock_guard<std::mutex> v(verrou);
  if (mission.etat != EN_COURS) {
    Serial.println("Pas de mission en cours (a ignore)");
    return;
  }
  mission.etat = ABANDON;
  Serial.println("Mission abandonnee");
}

// =====================================================================
//  BLE : l'ESP32 est le SERVEUR, le Pi est le CLIENT
// =====================================================================
const char* NOM_BLE = "MissionESP32";
const char* UUID_SERVICE = "dc4b8f4f-3f57-48aa-bfdf-b68a5a085ed0";
const char* UUID_CONFIG = "4a9c3a46-6da0-4610-b380-ca8d2e8678df";    // Pi -> ESP32 (écriture, 16 octets)
const char* UUID_COMMANDE = "c20ccd49-788d-434d-b9ec-133cdccb7d13";  // Pi -> ESP32 (écriture, 1 octet)
const char* UUID_MISSION = "e2b86479-a001-473d-9bca-69a74ab20d9d";   // ESP32 -> Pi (notification, 17 octets)

BLECharacteristic* caracMission;
volatile bool bleConnecte = false;

// écrit une valeur (x10) sur 2 octets, petit-boutiste : octet faible d'abord
void ecrireInt16(uint8_t* tampon, int position, float valeur) {
  int v = (int)lroundf(valeur * 10.0f);
  v = constrain(v, -32768, 32767);
  tampon[position] = v & 0xFF;
  tampon[position + 1] = (v >> 8) & 0xFF;
}

// lit une valeur de 2 octets (petit-boutiste) et la divise par 10
float lireInt16(const uint8_t* donnees, int position) {
  int16_t v = (int16_t)(donnees[position] | (donnees[position + 1] << 8));
  return v / 10.0f;
}

// Connexion / déconnexion du Pi
class CallbackServeur : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) override {
    bleConnecte = true;
    Serial.println("BLE : Pi connecte");
  }

  void onDisconnect(BLEServer* pServer) override {
    bleConnecte = false;
    Serial.println("BLE : Pi deconnecte");
    pServer->getAdvertising()->start();   // redevient visible
  }
};

// Le Pi écrit la configuration : 8 valeurs de 2 octets (x10)
class CallbackConfig : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pCharacteristic) override {
    if (pCharacteristic->getLength() < 16) {
      Serial.println("CONFIG trop courte (ignoree)");
      return;
    }
    uint8_t* d = pCharacteristic->getData();

    std::lock_guard<std::mutex> v(verrou);
    if (mission.etat == EN_COURS) {
      Serial.println("CONFIG ignoree (mission en cours)");
      return;
    }
    config.g = lireInt16(d, 0);
    config.vMaxHaut = lireInt16(d, 2);
    config.vMaxBas = lireInt16(d, 4);
    config.vMaxLat = lireInt16(d, 6);
    config.carburant = lireInt16(d, 8);
    config.hauteur = lireInt16(d, 10);
    config.seuil = lireInt16(d, 12);
    config.ralentissement = lireInt16(d, 14);
    Serial.println("CONFIG recue");
  }
};

// Le Pi écrit une commande : 1 = démarrer, 2 = abandonner
class CallbackCommande : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pCharacteristic) override {
    if (pCharacteristic->getLength() < 1) {
      return;
    }
    uint8_t commande = pCharacteristic->getData()[0];

    if (commande == 1) {
      demarrerMission();
    } else if (commande == 2) {
      abandonnerMission();
    }
  }
};

// Envoie l'état de la mission au Pi : 1 octet d'état + 8 valeurs de 2 octets (x10)
void envoyerMissionBLE(const Mission& m) {
  if (!bleConnecte) {
    return;
  }

  uint8_t tampon[17];
  tampon[0] = m.etat;
  ecrireInt16(tampon, 1, m.x);
  ecrireInt16(tampon, 3, m.y);
  ecrireInt16(tampon, 5, m.vx);
  ecrireInt16(tampon, 7, m.vy);
  ecrireInt16(tampon, 9, m.carburant);
  ecrireInt16(tampon, 11, m.cible);
  ecrireInt16(tampon, 13, m.roll);
  ecrireInt16(tampon, 15, m.score);

  caracMission->setValue(tampon, 17);
  caracMission->notify();
}

void demarrerBLE() {
  BLEDevice::init(NOM_BLE);

  BLEServer* serveur = BLEDevice::createServer();
  serveur->setCallbacks(new CallbackServeur());

  BLEService* service = serveur->createService(UUID_SERVICE);

  BLECharacteristic* caracConfig = service->createCharacteristic(
    UUID_CONFIG,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE);
  caracConfig->setCallbacks(new CallbackConfig());

  BLECharacteristic* caracCommande = service->createCharacteristic(
    UUID_COMMANDE,
    BLECharacteristic::PROPERTY_WRITE);
  caracCommande->setCallbacks(new CallbackCommande());

  caracMission = service->createCharacteristic(
    UUID_MISSION,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  caracMission->addDescriptor(new BLE2902());   // permet au client de s'abonner
  uint8_t depart[17] = {0};
  caracMission->setValue(depart, 17);

  service->start();

  BLEAdvertising* publicite = BLEDevice::getAdvertising();
  publicite->addServiceUUID(UUID_SERVICE);
  publicite->setScanResponse(true);
  publicite->start();

  Serial.println("BLE pret : MissionESP32 (advertising)");
}

// =====================================================================
//  TABLEAU DE BORD PHYSIQUE
// =====================================================================

// écrit un texte sur une ligne du LCD (complété par des espaces)
void ecrireLigne(int ligne, const char* texte) {
  char tampon[17];
  snprintf(tampon, sizeof(tampon), "%-16.16s", texte);
  lcd.setCursor(0, ligne);
  lcd.print(tampon);
}

void afficherLCD(const Mission& m) {
  char texte[40];

  if (m.etat == PRETE) {
    ecrireLigne(0, "Mission prete");
    snprintf(texte, sizeof(texte), "Angle:%+4d", (int)m.roll);
    ecrireLigne(1, texte);
  } else if (m.etat == EN_COURS) {
    // ligne 1 : altitude et vitesse verticale
    snprintf(texte, sizeof(texte), "Alt%3d Vv%+5.1f", (int)m.y, m.vy);
    ecrireLigne(0, texte);
    // ligne 2 : H = vitesse horizontale, C = carburant, A = angle
    snprintf(texte, sizeof(texte), "H%+5.1f C%3d A%+3d", m.vx, (int)m.carburant, (int)m.roll);
    ecrireLigne(1, texte);
  } else if (m.etat == SUCCES) {
    ecrireLigne(0, "SUCCES !");
    snprintf(texte, sizeof(texte), "Score:%5.1f m", m.score);
    ecrireLigne(1, texte);
  } else if (m.etat == ECHEC) {
    ecrireLigne(0, "ECHEC");
    snprintf(texte, sizeof(texte), "Vv:%+.1f Vh:%+.1f", m.vy, m.vx);
    ecrireLigne(1, texte);
  } else {
    ecrireLigne(0, "Mission");
    ecrireLigne(1, "abandonnee");
  }
}

// LED : vert = succès, rouge = échec, jaunes = proche des bornes
// les LED sont à pleine luminosité (le potentiomètre règle l'afficheur 7 segments)
void majTableauDeBord(const Mission& m, int luminosite) {
  bool vert = (m.etat == SUCCES);
  bool rouge = (m.etat == ECHEC);
  bool jauneGauche = (m.etat == EN_COURS && m.x < 15);
  bool jauneDroite = (m.etat == EN_COURS && m.x > 85);

  analogWrite(LED_VERTE, vert ? luminosite : 0);
  analogWrite(LED_ROUGE, rouge ? luminosite : 0);
  analogWrite(LED_JAUNE_GAUCHE, jauneGauche ? luminosite : 0);
  analogWrite(LED_JAUNE_DROITE, jauneDroite ? luminosite : 0);
}

// Buzzer :
//  - mission EN COURS : bips si approche dangereuse du sol
//  - succès : un son aigu, échec : un son grave
//  - mission PRETE : le bouton fait sonner le buzzer (test)
void gererBuzzer(const Mission& m, const Config& c, bool bouton) {
  static int etatPrecedent = -1;
  static int compteur = 0;
  static bool sonne = false;

  compteur++;

  if (m.etat != etatPrecedent) {
    noTone(PIN_BUZZER);
    sonne = false;
    if (m.etat == SUCCES) {
      tone(PIN_BUZZER, 3500, 400);
    } else if (m.etat == ECHEC) {
      tone(PIN_BUZZER, 1000, 900);
    }
    etatPrecedent = m.etat;
  }

  bool veutSonner = false;
  if (m.etat == EN_COURS) {
    bool danger = (m.y < 40 && -m.vy > c.seuil);
    veutSonner = danger && (compteur % 6 < 3);   // bip : 150 ms oui, 150 ms non
  } else if (m.etat == PRETE) {
    veutSonner = bouton;
  }

  if (veutSonner && !sonne) {
    tone(PIN_BUZZER, 2700);
    sonne = true;
  }
  if (!veutSonner && sonne) {
    noTone(PIN_BUZZER);
    sonne = false;
  }
}

// =====================================================================
//  TÂCHE DE SIMULATION (toutes les 50 ms)
// =====================================================================
void TacheSimulation(void* parametre) {
  TickType_t dernierReveil = xTaskGetTickCount();
  int compteur = 0;
  int etatPrecedentBLE = -1;
  int potLisse = lirePot();

  for (;;) {
    // 1) lecture des entrées (hors du mutex)
    float roll = lireRoll();
    bool bouton = (digitalRead(PIN_BOUTON) == LOW);

    int pot = lirePot();
    if (abs(pot - potLisse) > 40) {
      potLisse = pot;
    }
    int luminosite = map(potLisse, 0, 4095, 10, 255);

    // 2) mise à jour de la mission (dans le mutex)
    Mission copie;
    Config copieConfig;
    {
      std::lock_guard<std::mutex> v(verrou);
      mission.roll = roll;
      if (mission.etat == EN_COURS) {
        avancerSimulation(config, mission, roll, bouton);
      }
      copie = mission;
      copieConfig = config;
    }

    // 3) sorties (hors du mutex)
    luminositeAfficheur = luminosite;      // le potentiomètre règle l'afficheur
    majAfficheur(copie);
    majTableauDeBord(copie, 255);          // LED à pleine luminosité
    gererBuzzer(copie, copieConfig, bouton);
    if (compteur % 4 == 0) {          // LCD toutes les 200 ms
      afficherLCD(copie);
    }
    // notification BLE : toutes les 200 ms et à chaque changement d'état
    if (compteur % 4 == 0 || copie.etat != etatPrecedentBLE) {
      envoyerMissionBLE(copie);
      etatPrecedentBLE = copie.etat;
    }
    compteur++;

    vTaskDelayUntil(&dernierReveil, pdMS_TO_TICKS(50));
  }
}

// =====================================================================
//  SETUP / LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);
  Wire.begin();

  // réveille le MPU-6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission(true);

  lcd.init();
  lcd.backlight();

  pinMode(PIN_BOUTON, INPUT_PULLUP);
  pinMode(LED_VERTE, OUTPUT);
  pinMode(LED_ROUGE, OUTPUT);
  pinMode(LED_JAUNE_GAUCHE, OUTPUT);
  pinMode(LED_JAUNE_DROITE, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_DATA, OUTPUT);
  pinMode(PIN_CLOCK, OUTPUT);
  pinMode(PIN_LATCH, OUTPUT);
  for (int i = 0; i < NB_CHIFFRES; i++) {
    pinMode(PIN_CHIFFRE[i], OUTPUT);
  }
  eteindreChiffres();

  randomSeed(esp_random());
  demarrerBLE();

  xTaskCreate(TacheSimulation, "simulation", 8192, nullptr, tskIDLE_PRIORITY + 1, nullptr);
  xTaskCreate(TacheAfficheur, "afficheur", 3072, nullptr, tskIDLE_PRIORITY + 1, nullptr);

  Serial.println("Pret. s = demarrer, a = abandonner");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 's' || c == 'S') {
      demarrerMission();
    } else if (c == 'a' || c == 'A') {
      abandonnerMission();
    }
  }

  static unsigned long dernierAffichage = 0;
  if (millis() - dernierAffichage >= 500) {
    dernierAffichage = millis();

    Mission copie;
    {
      std::lock_guard<std::mutex> v(verrou);
      copie = mission;
    }
    Serial.printf("etat=%d x=%.2f y=%.2f vx=%.2f vy=%.2f carb=%.0f cible=%.0f roll=%.0f score=%.1f ble=%d\n",
                  copie.etat, copie.x, copie.y, copie.vx, copie.vy,
                  copie.carburant, copie.cible, copie.roll, copie.score, (int)bleConnecte);
  }

  delay(10);
}