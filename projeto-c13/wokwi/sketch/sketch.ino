#include <Arduino.h>
#include <ESP32Servo.h>
#include <math.h>
#include <WiFi.h>
#include <esp_system.h>
#include <PubSubClient.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <string.h>
#include <stdio.h>

#define MQTT_PREFIX "c213/colchao-7c41b9"
const char* WIFI_SSID = "Wokwi-GUEST";
const char* WIFI_PASS = "";
const char* MQTT_HOST = "test.mosquitto.org";
constexpr uint16_t MQTT_PORT = 1883;
const char* TOPICO_TELEMETRIA = MQTT_PREFIX "/telemetria";
const char* TOPICO_SP = MQTT_PREFIX "/setpoint";
const char* TOPICO_STATUS = MQTT_PREFIX "/status";

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

struct Telemetria {
    float sp, pv, erro, deltaErro, perturbacao, atuacao;
    bool remoto;
};
QueueHandle_t filaTelemetria = nullptr;
QueueHandle_t filaSetpoint = nullptr;
bool modoRemoto = false;
float spRemoto = 50.0f;
constexpr unsigned long INTERVALO_RECONEXAO = 5000;

void receberMQTT(char* topic, byte* payload, unsigned int length);
void tarefaMQTT(void* arg);
void publicarTelemetria(const Telemetria& dados);

const int PIN_POT_SP = 34;
const int PIN_POT_DIST = 35;
const int PIN_SERVO = 18;
const int PIN_LED_VERDE = 2; 
const int PIN_LED_VERMELHO = 4; 

Servo atuadorValvula;

constexpr float TS = 0.5f;
constexpr float TAU = 5.0f;
constexpr float P0 = 100.0f;
constexpr float KU = 0.8f;
constexpr float DMAX = 8.0f;
constexpr float TOL_ERRO = 2.0f;
constexpr unsigned long PERIODO_MS = 500;

float pressaoAtual = 100.0f;
float erroAnterior = 0.0f;
bool primeiraAmostra = true;
unsigned long ultimoTempo = 0;

const int baseRegras[5][5] = {
    {0, 0, 0, 1, 1}, // E = NG
    {0, 0, 1, 1, 2}, // E = NP
    {1, 2, 2, 2, 3}, // E = Z
    {1, 2, 3, 3, 4}, // E = PP
    {2, 3, 4, 4, 4}  // E = PG
};

struct ConjuntoFuzzy {
    float a, b, c, d;
};

float pertinencia(float x, const ConjuntoFuzzy &f);

const ConjuntoFuzzy conjuntosE[5] = {
    {-60.0f, -60.0f, -2.9f, -1.6f}, // NG
    { -2.9f,  -1.6f, -1.6f,  0.0f}, // NP
    { -1.6f,   0.0f,  0.0f,  1.3f}, // Z
    {  0.0f,   1.3f,  1.3f,  2.0f}, // PP
    {  1.3f,   2.0f, 78.0f, 78.0f}  // PG
};

const ConjuntoFuzzy conjuntosDE[5] = {
    {-8.8f, -8.8f, -8.8f, -4.4f}, // NG
    {-8.8f, -4.4f, -4.4f, -1.5f}, // NP
    {-4.4f, -1.5f,  1.5f,  4.4f}, // Z
    { 1.5f,  4.4f,  4.4f,  8.8f}, // PP
    { 4.4f,  8.8f,  8.8f,  8.8f}  // PG
};

const ConjuntoFuzzy conjuntosU[5] = {
    { 3,  4,  6,   7}, // AN
    {28, 29, 31,  32}, // AP
    {58, 59, 61,  62}, // AM
    {83, 84, 86,  87}, // AG
    {96, 97, 99, 100}  // AMG
};

float pertinencia(float x, const ConjuntoFuzzy &f) {
    if (x >= f.b && x <= f.c) return 1.0f;
    if (x <= f.a || x >= f.d) return 0.0f;
    if (x < f.b) return (x - f.a) / (f.b - f.a);
    return (f.d - x) / (f.d - f.c);
}

float calcularFuzzyMamdani(float erro, float deltaErro) {
    float eLim = constrain(erro, -60.0f, 78.0f);
    float deLim = constrain(deltaErro, -8.8f, 8.8f);
    float muE[5], muDE[5];
    float ativacaoSaida[5] = {0};

    for (int i = 0; i < 5; i++) {
        muE[i] = pertinencia(eLim, conjuntosE[i]);
        muDE[i] = pertinencia(deLim, conjuntosDE[i]);
    }

    for (int i = 0; i < 5; i++) {
        for (int j = 0; j < 5; j++) {
            float forca = min(muE[i], muDE[j]);
            int saida = baseRegras[i][j];
            ativacaoSaida[saida] = max(ativacaoSaida[saida], forca);
        }
    }

    float numerador = 0.0f;
    float denominador = 0.0f;
    for (int i = 0; i <= 200; i++) {
        float u = i * 0.5f;
        float muAgregado = 0.0f;
        for (int k = 0; k < 5; k++) {
            float muCortado = min(ativacaoSaida[k],
                                  pertinencia(u, conjuntosU[k]));
            muAgregado = max(muAgregado, muCortado);
        }
        numerador += u * muAgregado;
        denominador += muAgregado;
    }
    if (denominador <= 0.0f) return 0.0f;
    return numerador / denominador;
}

float lerSetpoint() {
    int raw = analogRead(PIN_POT_SP);
    if (raw < 1365) return 30.0f;
    if (raw < 2730) return 50.0f;
    return 80.0f;
}

float lerPerturbacao() {
    return analogRead(PIN_POT_DIST) * DMAX / 4095.0f;
}

float atualizarPlanta(float pv, float u, float d) {
    // PV[k+1] = PV[k] + 0.1*(100 - 0.8*u + d - PV[k])
    return pv + (TS / TAU) * (P0 - KU * u + d - pv);
}

void receberMQTT(char* topic, byte* payload, unsigned int length) {
    if (strcmp(topic, TOPICO_SP) != 0 || length == 0 || length > 5) return;
    int comando;
    if (length == 2 && memcmp(payload, "30", 2) == 0) comando = 30;
    else if (length == 2 && memcmp(payload, "50", 2) == 0) comando = 50;
    else if (length == 2 && memcmp(payload, "80", 2) == 0) comando = 80;
    else if (length == 5 && memcmp(payload, "local", 5) == 0) comando = 0;
    else return;
    xQueueOverwrite(filaSetpoint, &comando);
    Serial.printf("[MQTT] Comando recebido: %d (0 = local)\n", comando);
}

void publicarTelemetria(const Telemetria& dados) {
    char json[256];
    int n = snprintf(json, sizeof(json),
        "{\"sp\":%.0f,\"pv\":%.3f,\"erro\":%.3f,"
        "\"deltaErro\":%.3f,\"perturbacao\":%.3f,\"atuacao\":%.3f,"
        "\"modo\":\"%s\"}",
        dados.sp, dados.pv, dados.erro, dados.deltaErro,
        dados.perturbacao, dados.atuacao, dados.remoto ? "remoto" : "local");
    if (n > 0 && n < (int)sizeof(json)) {
        bool ok = mqtt.publish(TOPICO_TELEMETRIA, json, false);
        static unsigned long ultimoLog = 0;
        static bool primeiroLog = true;
        if (primeiroLog || millis() - ultimoLog >= 10000UL) {
            primeiroLog = false;
            ultimoLog = millis();
            Serial.printf("[MQTT] Publicacao local: %s | %s\n", ok ? "OK" : "FALHOU", TOPICO_TELEMETRIA);
            Serial.println(json);
        }
    }
}

void tarefaMQTT(void* arg) {
    (void)arg;
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    Serial.printf("[WiFi] Conectando a %s\n", WIFI_SSID);
    WiFi.begin(WIFI_SSID, WIFI_PASS, 6);
    mqtt.setServer(MQTT_HOST, MQTT_PORT);
    mqtt.setCallback(receberMQTT);
    mqtt.setBufferSize(512);
    mqtt.setKeepAlive(20);
    mqtt.setSocketTimeout(2);

    char clientId[40];
    snprintf(clientId, sizeof(clientId), "c213-7c41b9-%08lx",
             (unsigned long)esp_random());
    unsigned long ultimoWiFi = millis();
    unsigned long ultimoMQTT = millis() - INTERVALO_RECONEXAO;

    bool wifiEstavaConectado = false;
    for (;;) {
        unsigned long agora = millis();
        bool wifiConectado = WiFi.status() == WL_CONNECTED;
        if (wifiConectado && !wifiEstavaConectado) {
            Serial.print("[WiFi] Conectado! IP: ");
            Serial.println(WiFi.localIP());
        } else if (!wifiConectado && wifiEstavaConectado) {
            Serial.println("[WiFi] Conexao perdida");
        }
        wifiEstavaConectado = wifiConectado;
        if (!wifiConectado) {
            if (agora - ultimoWiFi >= INTERVALO_RECONEXAO) {
                ultimoWiFi = agora;
                Serial.printf("[WiFi] Tentando novamente. Status: %d\n", (int)WiFi.status());
                WiFi.reconnect();
            }
        } else {
            if (!mqtt.connected() && agora - ultimoMQTT >= INTERVALO_RECONEXAO) {
                ultimoMQTT = agora;
                Serial.printf("[MQTT] Conectando a %s:%u\n", MQTT_HOST, (unsigned int)MQTT_PORT);
                if (mqtt.connect(clientId, TOPICO_STATUS, 0, true, "offline")) {
                    if (mqtt.subscribe(TOPICO_SP, 0)) {
                        mqtt.publish(TOPICO_STATUS, "online", true);
                        Serial.printf("[MQTT] Conectado! Inscrito em %s\n", TOPICO_SP);
                    } else {
                        Serial.println("[MQTT] Falha ao solicitar inscricao");
                        mqtt.disconnect();
                    }
                } else {
                    Serial.printf("[MQTT] Falha na conexao. state=%d\n", mqtt.state());
                }
            }
            if (mqtt.connected()) {
                mqtt.loop();
                Telemetria dados;
                if (mqtt.connected() && xQueueReceive(filaTelemetria, &dados, 0) == pdTRUE) {
                    publicarTelemetria(dados);
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void setup() {
    Serial.begin(115200);
    analogReadResolution(12);
    pinMode(PIN_POT_SP, INPUT);
    pinMode(PIN_POT_DIST, INPUT);
    pinMode(PIN_LED_VERDE, OUTPUT);
    pinMode(PIN_LED_VERMELHO, OUTPUT);
    digitalWrite(PIN_LED_VERDE, LOW);
    digitalWrite(PIN_LED_VERMELHO, LOW);
    atuadorValvula.setPeriodHertz(50);
    atuadorValvula.attach(PIN_SERVO, 500, 2400);
    atuadorValvula.write(0);
    filaTelemetria = xQueueCreate(1, sizeof(Telemetria));
    filaSetpoint = xQueueCreate(1, sizeof(int));
    if (filaTelemetria && filaSetpoint) {
        if (xTaskCreate(tarefaMQTT, "mqtt", 8192, nullptr, 1, nullptr) != pdPASS) {
            Serial.println("# Falha ao iniciar tarefa MQTT; controle local ativo");
        }
    } else {
        Serial.println("# Falha ao criar filas; controle local ativo");
    }
    ultimoTempo = millis();
}

void loop() {
    unsigned long agora = millis();
    if (agora - ultimoTempo < PERIODO_MS) return;
    ultimoTempo = agora;

    int comando;

    if (filaSetpoint && xQueueReceive(filaSetpoint, &comando, 0) == pdTRUE) {
        modoRemoto = comando != 0;
        if (modoRemoto) spRemoto = (float)comando;
    }
    float sp = modoRemoto ? spRemoto : lerSetpoint();
    float d = lerPerturbacao();
    float erro = pressaoAtual - sp;
    float deltaErro = primeiraAmostra ? 0.0f : erro - erroAnterior;
    primeiraAmostra = false;
    erroAnterior = erro;
    float u = calcularFuzzyMamdani(erro, deltaErro);

    atuadorValvula.write((int)(u * 1.8f + 0.5f));

    bool aliviando = erro > TOL_ERRO;
    bool inflando = erro < -TOL_ERRO;
    digitalWrite(PIN_LED_VERDE, inflando ? HIGH : LOW);
    digitalWrite(PIN_LED_VERMELHO, aliviando ? HIGH : LOW);

    Serial.print("SP:"); Serial.print(sp, 2);
    Serial.print(",PV:"); Serial.print(pressaoAtual, 2);
    Serial.print(",E:"); Serial.print(erro, 2);
    Serial.print(",dE:"); Serial.print(deltaErro, 2);
    Serial.print(",Dist:"); Serial.print(d, 2);
    Serial.print(",u:"); Serial.println(u, 2);

    if (filaTelemetria) {
        Telemetria dados = {sp, pressaoAtual, erro, deltaErro, d, u, modoRemoto};
        xQueueOverwrite(filaTelemetria, &dados);
    }

    pressaoAtual = atualizarPlanta(pressaoAtual, u, d);
}
