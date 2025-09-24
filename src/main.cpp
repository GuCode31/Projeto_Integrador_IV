//////////////////////////////BIBLIOTECAS AUXILIARES//////////////////////////////////

#include <Arduino.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include <WiFi.h>
#include <PubSubClient.h>

//////////////////////////////MAPEAMENTO DE HARDWARE//////////////////////////////////

#define EXAMPLE 0     

////////////////////////////////DEFINIÇÃO DE VALORES//////////////////////////////////

#define EXAMPLE 2               

///////////////////////////////CONFIGURAÇÃO MÁQUINA DE ESTADOS////////////////////////

enum MachineStates
{
  Read_Acelerometer = 0,    // ESTADO: Leitura do acelerômetro
};

MachineStates CurrentState = Read_Acelerometer;

///////////////////////////////DECLARAÇÃO DE OBJETOS//////////////////////////////////

Adafruit_MPU6050 mpu;       // OBJETO DO SENSOR MPU6050

WiFiClient espClient;        // Cliente WiFi para MQTT
PubSubClient client(espClient);

///////////////////////////////DEFINIÇÃO DE VARIÁVEIS GLOBAIS/////////////////////////

// VARIÁVEIS DE FILTRO E CALIBRAÇÃO
const int CALIB_SAMPLES = 200;     // Quantidade de amostras para calibrar gravidade inicial
const float LPF_ALPHA = 0.99;      // Constante do filtro passa-baixa (0..1)
const unsigned long SAMPLE_DELAY_MS = 100; // Intervalo entre publicações em ms (2s)

unsigned long lastPublish = 0;     // Controle do tempo de publicação

// VARIÁVEIS DE GRAVIDADE ESTIMADA (g)
float grav_x = 0.0f, grav_y = 0.0f, grav_z = 0.0f;
bool calibrated = false;          // Flag de calibração

// VARIÁVEIS WIFI
const char* ssid = "WIFI_IOT_CFP_163";
const char* password = "Ac1ce6ss3@iot";

// VARIÁVEIS MQTT
const char* mqtt_server = "broker.hivemq.com"; // Broker público HiveMQ
const int mqtt_port = 1883;
const char* topic_temp = "mqtt/temp";
const char* topic_vib  = "mqtt/vibration";

///////////////////////////////DECLARAÇÃO DE FUNÇÕES//////////////////////////////////

void Acelerometer_Read();         // Função para leitura dinâmica do acelerômetro
void ExecuteMachineState();       // Função de execução da máquina de estados
void setup_wifi();                // Função de conexão WiFi
void reconnect_mqtt();            // Função de reconexão MQTT

///////////////////////////////DEFINIÇÃO DE FUNÇÕES///////////////////////////////////

// Função de execução da máquina de estados
void ExecuteMachineState()
{
  switch (CurrentState)
  {
    case Read_Acelerometer:        // Caso o estado seja leitura do acelerômetro
      Acelerometer_Read();         // Chama função de leitura
      break;                       // Encerra troca de casos
  }
}

// Função de conexão WiFi
void setup_wifi()
{
  delay(10);
  Serial.println();
  Serial.print("Conectando em: ");
  Serial.println(ssid);

  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED)
  {
    delay(500);
    Serial.print(".");
  }
  Serial.println("");
  Serial.println("WiFi conectado!");
  Serial.print("IP: ");
  Serial.println(WiFi.localIP());
}

// Função de reconexão MQTT (assíncrona)
void reconnect_mqtt()
{
  if (!client.connected())
  {
    Serial.print("Conectando no MQTT...");

    // Gera ClientID único baseado no MAC
    String clientId = "ESP32Client-" + String((uint32_t)ESP.getEfuseMac(), HEX);

    if (client.connect(clientId.c_str()))
    {
      Serial.println("Conectado!");
    }
    else
    {
      Serial.print("Falhou, rc=");
      Serial.print(client.state());
      Serial.println(" Tentando novamente em 5s...");
      delay(5000); // tenta a cada 5s
    }
  }
}

// Função de leitura do acelerômetro (apenas aceleração dinâmica em g)
void Acelerometer_Read()
{
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // Conversão para g
  float ax_g = a.acceleration.x / 9.80665f;
  float ay_g = a.acceleration.y / 9.80665f;
  float az_g = a.acceleration.z / 9.80665f;

  // Atualiza estimativa da gravidade com filtro passa-baixa
  if (!calibrated)
  {
    grav_x = ax_g;
    grav_y = ay_g;
    grav_z = az_g;
    calibrated = true;
  }
  else
  {
    grav_x = LPF_ALPHA * grav_x + (1.0f - LPF_ALPHA) * ax_g;
    grav_y = LPF_ALPHA * grav_y + (1.0f - LPF_ALPHA) * ay_g;
    grav_z = LPF_ALPHA * grav_z + (1.0f - LPF_ALPHA) * az_g;
  }

  // Remove a gravidade → sobra apenas aceleração dinâmica (vibração)
  float ax_dyn = ax_g - grav_x;
  float ay_dyn = ay_g - grav_y;
  float az_dyn = az_g - grav_z;

  // Calcula magnitude da aceleração dinâmica
  float magnitude_dyn = sqrt(ax_dyn * ax_dyn + ay_dyn * ay_dyn + az_dyn * az_dyn);

  // Impressão dos valores no Serial
  Serial.print("Aceleracao dinamica (g) -> X: ");
  Serial.print(ax_dyn, 4);
  Serial.print(" | Y: ");
  Serial.print(ay_dyn, 4);
  Serial.print(" | Z: ");
  Serial.print(az_dyn, 4);
  Serial.print(" | Magnitude: ");
  Serial.print(magnitude_dyn, 4);
  Serial.println(" g");

  Serial.print("Temperature: ");
  Serial.print(temp.temperature);
  Serial.println(" degC");

  // --- PUBLICAÇÃO MQTT ---  
  if (client.connected())  // Só publica se conectado
  {
    char msgTemp[16];
    char msgVib[16];

    dtostrf(temp.temperature, 4, 2, msgTemp);
    dtostrf(magnitude_dyn, 4, 3, msgVib);

    client.publish(topic_temp, msgTemp);
    client.publish(topic_vib, msgVib);
  }
}

///////////////////////////////CONFIGURAÇÃO INICIAL///////////////////////////////////

void setup()
{
  Serial.begin(115200);
  while (!Serial) delay(10); // Aguarda abertura da serial em placas específicas

  Serial.println("Teste MPU6050 - Medicao de Vibracao e MQTT");

  // Inicializa sensor
  if (!mpu.begin()) {
    Serial.println("Falha ao encontrar o chip MPU6050");
    while (1) delay(10);
  }
  Serial.println("MPU6050 encontrado!");

  // Configuração dos ranges
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_94_HZ);

  // Calibração inicial da gravidade (sensor em repouso)
  Serial.print("Calibrando gravidade (mantenha o sensor parado)... ");
  float sx = 0, sy = 0, sz = 0;
  for (int i = 0; i < CALIB_SAMPLES; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    sx += a.acceleration.x / 9.80665f;
    sy += a.acceleration.y / 9.80665f;
    sz += a.acceleration.z / 9.80665f;
    delay(10);
  }

  grav_x = sx / CALIB_SAMPLES;
  grav_y = sy / CALIB_SAMPLES;
  grav_z = sz / CALIB_SAMPLES;
  calibrated = true;

  Serial.println("OK!");
  Serial.print("Gravidade inicial (g): X=");
  Serial.print(grav_x, 3);
  Serial.print(" | Y=");
  Serial.print(grav_y, 3);
  Serial.print(" | Z=");
  Serial.println(grav_z, 3);

  // Conecta WiFi e MQTT
  setup_wifi();
  client.setServer(mqtt_server, mqtt_port);

  client.setKeepAlive(60);   // mantém sessão MQTT ativa por 60s
}

///////////////////////////////FUNÇÃO PRINCIPAL///////////////////////////////////////

void loop()
{
  reconnect_mqtt();                 // Mantém conexão MQTT
  client.loop();                    // Atualiza MQTT

  // Publica a cada intervalo definido
  if (millis() - lastPublish >= SAMPLE_DELAY_MS)
  {
    ExecuteMachineState();          // Executa máquina de estados
    lastPublish = millis();
  }
}
