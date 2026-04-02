/*
 * ============================================================
 * PROJET : SURVEILLANCE PANNEAU SOLAIRE - ESP32
 * Auteur  : IST Gounghin - RIT2/EII2
 *
 * Architecture :
 *   ESP32 → Firebase Realtime DB ← Application Mobile (Flutter/Web)
 *
 * Composants :
 *   - ESP32 DevKit
 *   - Capteur température  : LM35 sur A0 (GPIO36)
 *   - Capteur intensité     : ACS712 sur A3 (GPIO39)
 *   - Capteur tension batt  : Diviseur résistif sur A1 (GPIO34)
 *   - Capteur tension plaque: Diviseur résistif sur A2 (GPIO35)
 *   - LCD 16x2 I2C          : SDA=GPIO21, SCL=GPIO22
 *   - Relais                : GPIO23
 *
 * Librairies requises (Arduino Library Manager) :
 *   - LiquidCrystal_I2C  (Frank de Brabander)
 *   - Firebase ESP Client (mobizt) >= v4.x
 *
 * ============================================================
 * CONFIGURATION DIVISEUR RÉSISTIF POUR CAPTEURS DE TENSION :
 *   Vout = Vin * R2 / (R1 + R2)
 *   Pour mesurer jusqu'à 25V avec ADC 3.3V ESP32 :
 *     R1 = 100kΩ, R2 = 15kΩ  → facteur = 25V/3.3V ≈ 7.58
 *   Formule : Vreelle = Vadc * (R1+R2)/R2
 *             Vreelle = Vadc * (100+15)/15 = Vadc * 7.67
 *
 * CAPTEUR ACS712 (intensité) :
 *   Modèle 20A : 100mV/A
 *   ATTENTION : Si ACS712 alimenté en 3.3V → offset = 1.65V (Vcc/2)
 *               Si ACS712 alimenté en 5V  → offset = 2.5V  (+ pont diviseur obligatoire sur sortie)
 *   Courant = (Vadc - offset) / 0.1
 * ============================================================
 */

// ==================== LIBRAIRIES ====================
// CORRECTION : FirebaseESP32.h remplacé par Firebase_ESP_Client.h (mobizt v4+)
#include <WiFi.h>
#include <Firebase_ESP_Client.h>
#include <LiquidCrystal_I2C.h>

// CORRECTION : chemins d'addons corrects pour Firebase ESP Client v4+
#include <addons/TokenHelper.h>
#include <addons/RTDBHelper.h>

// ==================== CONFIGURATION WIFI & FIREBASE ====================
#define WIFI_SSID       "VOTRE_SSID"
#define WIFI_PASSWORD   "VOTRE_MOT_DE_PASSE"

// CORRECTION : DATABASE_URL doit contenir l'URL complète avec https://
// Format : "https://VOTRE_PROJET-default-rtdb.firebaseio.com/"
#define DATABASE_URL    "https://VOTRE_PROJET-default-rtdb.firebaseio.com/"
#define FIREBASE_AUTH   "VOTRE_DATABASE_SECRET"
// (Firebase Console → Paramètres projet → Comptes de service → Secret de base de données)

// ==================== BROCHES ====================
#define PIN_TEMP         36   // GPIO36 (VP) - LM35
#define PIN_INTENSITE    39   // GPIO39 (VN) - ACS712
#define PIN_TENSION_BATT 34   // GPIO34 - Diviseur résistif batterie
#define PIN_TENSION_PLAQ 35   // GPIO35 - Diviseur résistif plaque
#define PIN_RELAIS       23   // GPIO23 - Relais

// ==================== CONSTANTES CALIBRATION ====================
// Diviseur résistif : R1=100kΩ, R2=15kΩ
#define FACTEUR_TENSION  7.67f   // (R1+R2)/R2

// ACS712 20A
#define ACS712_OFFSET    1.65f   // Vcc/2 = 3.3V/2 (si alimentation 3.3V)
                                 // Remplacer par 2.5f si alimenté en 5V avec pont diviseur
#define ACS712_SENSIB    0.1f    // Sensibilité (V/A)

// Référence ADC ESP32
#define ADC_REF          3.3f
#define ADC_RESOLUTION   4095.0f

// Seuils d'alerte
#define SEUIL_TENSION_HAUTE_BATT  14.5f  // V
#define SEUIL_TENSION_HAUTE_PLAQ  20.0f  // V
#define SEUIL_TENSION_BASSE_BATT  11.0f  // V
#define SEUIL_TENSION_BASSE_PLAQ  12.0f  // V
#define SEUIL_TEMP_HAUTE          60.0f  // °C

// ==================== OBJETS ====================
LiquidCrystal_I2C lcd(0x27, 16, 2);

// CORRECTION : FirebaseData, FirebaseConfig, FirebaseAuth sont inchangés (v4)
FirebaseData   fbData;
FirebaseConfig fbConfig;
FirebaseAuth   fbAuth;

// ==================== VARIABLES GLOBALES ====================
float tensionBatterie = 0;
float tensionPlaque   = 0;
float temperatureC    = 0;
float intensite       = 0;
float puissance       = 0;

bool  relaisEtat      = true;   // true = relais fermé (en charge)
bool  alerteActive    = false;

unsigned long dernierEnvoi      = 0;
unsigned long dernierLectureCmd = 0;
const long    INTERVALLE_ENVOI  = 5000;  // Envoi Firebase toutes les 5s
const long    INTERVALLE_CMD    = 2000;  // Lecture commandes toutes les 2s

// ==================== PROTOTYPES ====================
float  lireTemperature();
float  lireIntensiteACS712();
float  lireTension(int pin);
void   afficherLCD();
void   envoyerFirebase();
void   lireCommandeFirebase();
void   controlerRelais(bool etat);
String determinerEtat();

// ==================== SETUP ====================
void setup() {
  Serial.begin(115200);

  // LCD
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Demarrage...");

  // Relais
  pinMode(PIN_RELAIS, OUTPUT);
  controlerRelais(true); // Relais fermé par défaut

  // WiFi
  Serial.print("Connexion WiFi");
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  int tentatives = 0;
  while (WiFi.status() != WL_CONNECTED && tentatives < 20) {
    delay(500);
    Serial.print(".");
    tentatives++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi connecte : " + WiFi.localIP().toString());
    lcd.setCursor(0, 1);
    lcd.print("WiFi OK");
  } else {
    Serial.println("\nWiFi ECHEC - mode hors ligne");
    lcd.setCursor(0, 1);
    lcd.print("WiFi ECHEC");
  }

  // Firebase : initialisé seulement si WiFi disponible
  if (WiFi.status() == WL_CONNECTED) {
    // CORRECTION : utiliser database_url (String) et non host (déprécié)
    fbConfig.database_url = DATABASE_URL;
    // CORRECTION : legacy token pour auth par secret
    fbConfig.signer.tokens.legacy_token = FIREBASE_AUTH;
    // Callback de statut du token (fourni par TokenHelper.h)
    fbConfig.token_status_callback = tokenStatusCallback;

    Firebase.begin(&fbConfig, &fbAuth);
    Firebase.reconnectWiFi(true);

    // CORRECTION : Firebase.RTDB.xxx remplace Firebase.xxx (API v4+)
    Firebase.RTDB.setBool(&fbData, "/commande/relais", true);
    Firebase.RTDB.setString(&fbData, "/etat/connexion", "en_ligne");
  }

  delay(2000);
  lcd.clear();
}

// ==================== BOUCLE PRINCIPALE ====================
void loop() {
  unsigned long now = millis();

  // ---- Lecture des capteurs ----
  tensionBatterie = lireTension(PIN_TENSION_BATT);
  tensionPlaque   = lireTension(PIN_TENSION_PLAQ);
  temperatureC    = lireTemperature();
  intensite       = lireIntensiteACS712();
  puissance       = fabsf(tensionBatterie * intensite); // CORRECTION : fabsf() pour float

  // ---- Affichage LCD ----
  afficherLCD();

  // ---- Lecture commandes Firebase ----
  if (now - dernierLectureCmd >= (unsigned long)INTERVALLE_CMD) {
    dernierLectureCmd = now;
    lireCommandeFirebase();
  }

  // ---- Envoi données vers Firebase ----
  if (now - dernierEnvoi >= (unsigned long)INTERVALLE_ENVOI) {
    dernierEnvoi = now;
    envoyerFirebase();
  }

  // ---- Contrôle automatique (protection) ----
  // Surtension batterie → couper automatiquement
  if (tensionBatterie > SEUIL_TENSION_HAUTE_BATT) {
    if (relaisEtat) {
      controlerRelais(false);
      // CORRECTION : Firebase.RTDB.xxx
      Firebase.RTDB.setString(&fbData, "/alertes/type",        "SURTENSION_BATTERIE");
      Firebase.RTDB.setFloat(&fbData,  "/alertes/valeur",       tensionBatterie);
      Firebase.RTDB.setInt(&fbData,    "/alertes/horodatage",   (int)(now / 1000));
    }
  }
  // Température haute → couper automatiquement
  if (temperatureC > SEUIL_TEMP_HAUTE) {
    if (relaisEtat) {
      controlerRelais(false);
      Firebase.RTDB.setString(&fbData, "/alertes/type",        "SURCHAUFFE");
      Firebase.RTDB.setFloat(&fbData,  "/alertes/valeur",       temperatureC);
      Firebase.RTDB.setInt(&fbData,    "/alertes/horodatage",   (int)(now / 1000));
    }
  }

  delay(500);
}

// ==================== FONCTIONS LECTURE CAPTEURS ====================

float lireTension(int pin) {
  // Moyenne sur 10 lectures pour stabilité
  long somme = 0;
  for (int i = 0; i < 10; i++) {
    somme += analogRead(pin);
    delay(5);
  }
  float valeurADC = (somme / 10.0f) * (ADC_REF / ADC_RESOLUTION);
  return valeurADC * FACTEUR_TENSION;
}

float lireTemperature() {
  // LM35 : 10mV/°C → T(°C) = Vout(V) * 100
  int raw = analogRead(PIN_TEMP);
  float volts = raw * (ADC_REF / ADC_RESOLUTION);
  return volts * 100.0f;
}

float lireIntensiteACS712() {
  // ACS712 : courant = (Vout - Voffset) / sensibilité
  long somme = 0;
  for (int i = 0; i < 20; i++) {
    somme += analogRead(PIN_INTENSITE);
    delay(1);
  }
  float volts   = (somme / 20.0f) * (ADC_REF / ADC_RESOLUTION);
  float courant = (volts - ACS712_OFFSET) / ACS712_SENSIB;
  return fabsf(courant); // CORRECTION : fabsf() pour float
}

// ==================== AFFICHAGE LCD ====================
void afficherLCD() {
  static int page = 0;
  static unsigned long dernierChangement = 0;

  if (millis() - dernierChangement > 3000) {
    page = (page + 1) % 3;
    dernierChangement = millis();
    lcd.clear();
  }

  switch (page) {
    case 0:
      lcd.setCursor(0, 0);
      lcd.print("VB:"); lcd.print(tensionBatterie, 1); lcd.print("V");
      lcd.setCursor(9, 0);
      lcd.print("I:"); lcd.print(intensite, 1); lcd.print("A");
      lcd.setCursor(0, 1);
      lcd.print("VP:"); lcd.print(tensionPlaque, 1); lcd.print("V");
      lcd.setCursor(9, 1);
      lcd.print(relaisEtat ? "ON " : "OFF");
      break;

    case 1:
      lcd.setCursor(0, 0);
      lcd.print("Temp: "); lcd.print(temperatureC, 1); lcd.print(" C");
      lcd.setCursor(0, 1);
      lcd.print("Puis: "); lcd.print(puissance, 1); lcd.print(" W");
      break;

    case 2:
      lcd.setCursor(0, 0);
      lcd.print("Etat: ");
      lcd.print(determinerEtat());
      lcd.setCursor(0, 1);
      lcd.print(WiFi.status() == WL_CONNECTED ? "WiFi: OK" : "WiFi: HORS LG");
      break;
  }
}

// ==================== ENVOI FIREBASE ====================
void envoyerFirebase() {
  // CORRECTION : Firebase.ready() vérifie la connexion (v4)
  if (!Firebase.ready() || WiFi.status() != WL_CONNECTED) return;

  FirebaseJson json;
  json.set("tensionBatterie", tensionBatterie);
  json.set("tensionPlaque",   tensionPlaque);
  json.set("temperature",     temperatureC);
  json.set("intensite",       intensite);
  json.set("puissance",       puissance);
  json.set("relaisEtat",      relaisEtat);
  json.set("etatSysteme",     determinerEtat());
  json.set("timestamp",       (int)(millis() / 1000));

  // CORRECTION : Firebase.RTDB.updateNode remplace Firebase.updateNode
  if (!Firebase.RTDB.updateNode(&fbData, "/mesures", &json)) {
    Serial.println("Erreur Firebase : " + fbData.errorReason());
  } else {
    Serial.println("Firebase OK → VB:" + String(tensionBatterie) +
                   "V VP:" + String(tensionPlaque) +
                   "V T:" + String(temperatureC) + "C");
  }
}

// ==================== LECTURE COMMANDE FIREBASE ====================
void lireCommandeFirebase() {
  if (!Firebase.ready() || WiFi.status() != WL_CONNECTED) return;

  // CORRECTION : Firebase.RTDB.getBool remplace Firebase.getBool
  if (Firebase.RTDB.getBool(&fbData, "/commande/relais")) {
    bool commandeRelais = fbData.boolData();
    if (commandeRelais != relaisEtat) {
      controlerRelais(commandeRelais);
      Serial.println("Commande recue → Relais " + String(commandeRelais ? "ON" : "OFF"));
    }
  }
}

// ==================== CONTRÔLE RELAIS ====================
void controlerRelais(bool etat) {
  relaisEtat = etat;
  // Relais actif LOW : LOW = fermé (en charge), HIGH = ouvert (coupé)
  digitalWrite(PIN_RELAIS, etat ? LOW : HIGH);

  if (Firebase.ready()) {
    // CORRECTION : Firebase.RTDB.xxx
    Firebase.RTDB.setBool(&fbData, "/etat/relais", etat);
    Firebase.RTDB.setString(&fbData, "/etat/charge", etat ? "en_charge" : "coupe");
  }
}

// ==================== DÉTERMINATION ÉTAT SYSTÈME ====================
String determinerEtat() {
  if (temperatureC    > SEUIL_TEMP_HAUTE)                                  return "SURCHAUFFE";
  if (tensionBatterie > SEUIL_TENSION_HAUTE_BATT)                          return "SURTENSION";
  if (tensionBatterie < SEUIL_TENSION_BASSE_BATT && tensionPlaque > 10.0f) return "BATT_FAIBLE";
  if (tensionPlaque   < SEUIL_TENSION_BASSE_PLAQ && temperatureC  > 14.0f) return "PB_PLAQUE";
  if (!relaisEtat)                                                          return "COUPE";
  return "NORMAL";
}
