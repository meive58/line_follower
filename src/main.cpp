/**
 * @file main.cpp
 * @brief Código principal do Seguidor de Linha com ESP32
 * 
 * Componentes:
 * - Array de sensores QTR-8 Digital
 * - Giroscópio/Acelerômetro MPU-6050
 * - Encoders de quadratura para motores N20
 * - Motores DC N20 com ponte H
 * 
 * @author Meive
 * @date 2026
 */

#include <Arduino.h>
#include <BluetoothSerial.h>
#include "pin_config.h"
#include "qtr_sensor.h"
#include "mpu6050.h"
#include "encoder.h"
#include "motor_driver.h"
#include "pid_controller.h"
#include "track_mapper.h"

// ============================================================================
// CONSTANTES E CONFIGURAÇÕES
// ============================================================================

// Velocidade base do robô (0-255)
#define BASE_SPEED          100

// Ganhos do PID para seguir linha (AJUSTE CONFORME NECESSÁRIO)
#define PID_KP              0.2f
#define PID_KI              0.001f
#define PID_KD              0.5f

// Intervalo de atualização em ms
#define UPDATE_INTERVAL_MS  5

// Diâmetro da roda em mm
#define WHEEL_DIAMETER_MM   22.0f

// Estados do robô
enum RobotState {
    STATE_IDLE,         // Parado, aguardando comando
    STATE_CALIBRATING,  // Calibrando sensores
    STATE_RUNNING,      // Seguindo linha
    STATE_MAPPING,      // Seguindo linha e mapeando a pista
    STATE_LOST,         // Linha perdida
    STATE_FINISHED      // Fim do percurso
};

// ============================================================================
// OBJETOS GLOBAIS
// ============================================================================

QTRSensorArray qtrSensors;
MPU6050Sensor mpu;
Encoder encoderLeft;
Encoder encoderRight;
MotorDriver motors;
PIDController linePID;
TrackMapper trackMapper;
BluetoothSerial SerialBT;

// Estado atual do robô
RobotState currentState = STATE_IDLE;

// Estado ao qual retornar quando a linha for recuperada
RobotState stateBeforeLost = STATE_RUNNING;

// Variáveis de controle
unsigned long lastUpdateTime = 0;

// Lateral sensors
uint16_t lateralRightSensor = 0;  // Right lateral IR sensor value (GPIO 35)
uint16_t lateralLeftSensor = 0;   // Left lateral IR sensor value (GPIO 36)

// ============================================================================
// PROTÓTIPOS DE FUNÇÕES
// ============================================================================

void initializeSensors();
void calibrateSensors();
void updateSensors();
void followLine();
void handleLineLost();
void printDebugInfo();
void processBluetoothCommands();
void startCountdown();

// ============================================================================
// SETUP
// ============================================================================

void setup() {
    motors.brake();
    Serial.begin(115200);
    delay(1000);
    
    Serial.println("=====================================");
    Serial.println("   SEGUIDOR DE LINHA - ESP32");
    Serial.println("=====================================");
    Serial.println();
    
    // Configura LED de status
    //pinMode(LED_STATUS, OUTPUT);
    //digitalWrite(LED_STATUS, LOW);
    
    // Inicializa Bluetooth
    SerialBT.begin("LineFollower_ESP32");
    Serial.println("[BT] Bluetooth iniciado: LineFollower_ESP32");
    
    // Inicializa todos os sensores e atuadores
    initializeSensors();
    
    Serial.println();
    Serial.println("[SISTEMA] Pronto!");
    Serial.println("[BT] Comandos disponiveis:");
    Serial.println("[BT]   C - Calibrar sensores");
    Serial.println("[BT]   S - Iniciar (Start)");
    Serial.println("[BT]   T - Iniciar com mapeamento da pista");
    Serial.println("[BT]   M - Enviar mapa da pista");
    Serial.println("[BT]   P - Parar (Stop)");
    Serial.println();
    
    SerialBT.println("LineFollower Pronto!");
    SerialBT.println("Comandos: C=Calibrar, S=Start, T=Mapear, M=Mapa, P=Parar");
    
    currentState = STATE_IDLE;
}

// ============================================================================
// LOOP PRINCIPAL
// ============================================================================

void loop() {
    // Processa comandos Bluetooth
    processBluetoothCommands();
    
    // Loop de controle com intervalo fixo
    unsigned long now = millis();
    if (now - lastUpdateTime >= UPDATE_INTERVAL_MS) {
        lastUpdateTime = now;
        
        // Atualiza leituras dos sensores
        updateSensors();
        
        // Máquina de estados
        switch (currentState) {
            case STATE_IDLE:
                // LED pisca lentamente
                motors.brake();
                //digitalWrite(LED_STATUS, (millis() / 1000) % 2);
                break;
                
            case STATE_RUNNING:
                // LED aceso
                //digitalWrite(LED_STATUS, HIGH);
                followLine();
                break;
                
            case STATE_MAPPING:
                //digitalWrite(LED_STATUS, HIGH);
                followLine();
                trackMapper.update();
                break;
                
            case STATE_LOST:
                // LED pisca rapidamente
                //digitalWrite(LED_STATUS, (millis() / 100) % 2);
                handleLineLost();
                if (stateBeforeLost == STATE_MAPPING) trackMapper.holdPosition();
                break;
                
            case STATE_FINISHED:
                motors.brake();
                //digitalWrite(LED_STATUS, LOW);
                break;
                
            default:
                break;
        }
    }
}

// ============================================================================
// FUNÇÕES DE INICIALIZAÇÃO
// ============================================================================

void initializeSensors() {
    Serial.println("[INIT] Inicializando sensores...");
    SerialBT.println("[INIT] Inicializando sensores...");
    
    // Array de pinos do QTR-8
    uint8_t qtrPins[QTR_SENSOR_COUNT] = {
        QTR_SENSOR_0, QTR_SENSOR_1, QTR_SENSOR_2, QTR_SENSOR_3,
        QTR_SENSOR_4, QTR_SENSOR_5, QTR_SENSOR_6, QTR_SENSOR_7
    };
    
    // Inicializa sensores QTR-8
    qtrSensors.init(qtrPins, QTR_EMITTER_PIN);

    // Initializa sensores QTR laterais
    pinMode(SENSOR_LATERAL_RIGHT, INPUT);
    pinMode(SENSOR_LATERAL_LEFT, INPUT);
    Serial.println("[INIT] Sensor lateral configurado (GPIO 35 and 36)");
    
    
    // Inicializa MPU-6050
    if (!mpu.init(MPU_SDA_PIN, MPU_SCL_PIN, MPU_I2C_ADDRESS)) {
        Serial.println("[ERRO] Falha ao inicializar MPU-6050!");
        SerialBT.println("[ERRO] Falha ao inicializar MPU-6050!");
    }
    
    // Inicializa encoders
    encoderLeft.init(ENCODER_LEFT_A, ENCODER_LEFT_B, ENCODER_PPR, GEAR_RATIO, 0);
    encoderRight.init(ENCODER_RIGHT_A, ENCODER_RIGHT_B, ENCODER_PPR, GEAR_RATIO, 1);
    
    
    // Inicializa motores (L9110S - sem pino Enable)
    motors.init(
        MOTOR_LEFT_IA, MOTOR_LEFT_IB,
        MOTOR_RIGHT_IA, MOTOR_RIGHT_IB,
        PWM_FREQUENCY, PWM_RESOLUTION
        
    );
    
    // Inicializa controlador PID
    linePID.init(PID_KP, PID_KI, PID_KD);
    linePID.setOutputLimits(-255, 255);

    // Inicializa mapeamento da pista
    trackMapper.init(&encoderLeft, &encoderRight, &mpu, WHEEL_DIAMETER_MM);

    Serial.println("[INIT] Sensores inicializados!");
}

// ============================================================================
// FUNÇÕES DE CALIBRAÇÃO
// ============================================================================

void calibrateSensors() {
    currentState = STATE_CALIBRATING;
    
    Serial.println("\n========== CALIBRAÇÃO ==========");
    SerialBT.println("\n========== CALIBRAÇÃO ==========");
    
    // Pisca LED durante calibração
    //digitalWrite(LED_STATUS, HIGH);

    // Calibra giroscópio (manter parado)
    Serial.println("\n[CALIB] Mantenha o robô IMÓVEL...");
    SerialBT.println("\n[CALIB] Mantenha o robô IMÓVEL...");
    delay(2000);
    mpu.calibrateGyro(500);

    /*
    Serial.println("\n[CALIB] Testando motores...");
    Serial.println("\n[CALIB] Frente");
    SerialBT.println("\n[CALIB] Frente");
    motors.forward(BASE_SPEED);
    delay(10000);
    Serial.println("\n[CALIB] Trás");
    SerialBT.println("\n[CALIB] Trás");
    motors.backward(BASE_SPEED);
    delay(10000);
    Serial.println("\n[CALIB] Esquerda");
    SerialBT.println("\n[CALIB] Esquerda");
    motors.turnLeft(BASE_SPEED);
    delay(10000);
    Serial.println("\n[CALIB] Direita");
    SerialBT.println("\n[CALIB] Direita");
    motors.turnRight(BASE_SPEED);
    delay(10000);
    motors.brake();
    */

    // Calibra sensores de linha (mover sobre a linha)
    Serial.println("\n[CALIB] Mova o robô sobre a linha...");
    SerialBT.println("\n[CALIB] Mova o robô sobre a linha...");
    delay(1000);
    qtrSensors.calibrate();
    
    //digitalWrite(LED_STATUS, LOW);
    
    Serial.println("\n[CALIB] Calibração concluída!");
    SerialBT.println("\n[CALIB] Calibração concluída!");
    Serial.println("================================\n");
    SerialBT.println("================================\n");
    
    currentState = STATE_IDLE;
}

// ============================================================================
// FUNÇÕES DE ATUALIZAÇÃO
// ============================================================================

void updateSensors() {
    // Atualiza MPU-6050 (filtro complementar)
    mpu.update();
    
    // Atualiza cálculo de velocidade dos encoders
    encoderLeft.update();
    encoderRight.update();
    
    
    // Read lateral sensor values
    lateralRightSensor = analogRead(SENSOR_LATERAL_RIGHT);
    lateralLeftSensor = analogRead(SENSOR_LATERAL_LEFT);

}

// ============================================================================
// FUNÇÕES DE CONTROLE
// ============================================================================

void followLine() {
    
    // Lê posição da linha
    uint16_t position = qtrSensors.readLinePositionWhite();
    
    // Verifica se perdeu a linha
    if (qtrSensors.isLineLost()) {
        stateBeforeLost = currentState;
        currentState = STATE_LOST;
        return;
    }
    
    // Calcula erro (-3500 a +3500)
    int16_t error = qtrSensors.getError();
    
    // Calcula correção PID
    float correction = linePID.compute(error);
    
    // Aplica correção às velocidades dos motores
    int16_t leftSpeed = BASE_SPEED + correction;
    int16_t rightSpeed = BASE_SPEED - correction;
    
    // Garante que as velocidades estejam no range válido
    leftSpeed = constrain(leftSpeed, -255, 255);
    rightSpeed = constrain(rightSpeed, -255, 255);
    
    // Define velocidades dos motores
    motors.setSpeeds(leftSpeed, rightSpeed);
    
    // Debug (descomente para ver valores)
    printDebugInfo();
}

void handleLineLost() {
    static unsigned long lostTime = 0;
    static int16_t lastKnownDirection = 0;
    
    // Primeira vez perdendo a linha
    if (lostTime == 0) {
        lostTime = millis();
        lastKnownDirection = qtrSensors.getError();
        Serial.println("[WARN] Linha perdida!");
        SerialBT.println("[WARN] Linha perdida!");
    }
    
    // Tenta recuperar girando na última direção conhecida
    if (lastKnownDirection < 0) {
        motors.setSpeeds(-80, 80); // Gira para esquerda
    } else {
        motors.setSpeeds(80, -80); // Gira para direita
    }
    
    // Verifica se encontrou a linha
    if (!qtrSensors.isLineLost()) {
        Serial.println("[INFO] Linha recuperada!");
        SerialBT.println("[INFO] Linha recuperada!");
        currentState = stateBeforeLost;
        linePID.reset();
        lostTime = 0;
        return;
    }
    
    // Timeout - desiste após 3 segundos
    if (millis() - lostTime > 3000) {
        Serial.println("[ERRO] Timeout - parando o robô");
        motors.brake();
        currentState = STATE_IDLE;
        lostTime = 0;
    }
}

// ============================================================================
// FUNÇÕES DE DEBUG
// ============================================================================

void printDebugInfo() {
    static unsigned long lastPrint = 0;
    
    // Imprime a cada 200ms
    if (millis() - lastPrint < 200) return;
    lastPrint = millis();
    
    // Estado dos sensores QTR-8 (visual)
    uint16_t sensorValues[QTR_SENSOR_COUNT];
    qtrSensors.getSensorValues(sensorValues);
    
    Serial.print("QTR:[");
    for (uint8_t i = 0; i < QTR_SENSOR_COUNT; i++) {
        // Threshold de 500 para considerar "sobre a linha"
        if (sensorValues[i] > 500) {
            Serial.print("#");  // Sensor detectando linha (nível alto)
            SerialBT.println("#");
        } else {
            Serial.print("_");  // Sensor fora da linha (nível baixo)
            SerialBT.println("_");
        }
    }
    Serial.print("] | ");
    
    // Posição da linha
    Serial.printf("Pos:%4d | ", qtrSensors.getLastPosition());
    SerialBT.printf("Pos:%4d |", qtrSensors.getLastPosition());
    
    // Erro e PID
    Serial.printf("Err:%5d | P:%.1f I:%.1f D:%.1f | ", 
                  qtrSensors.getError(),
                  linePID.getP(), linePID.getI(), linePID.getD());
    
    // Sensores laterais
    if (lateralRightSensor > 500) {
            Serial.print("LR: #");
            SerialBT.print("LR: #");
        } else {
            Serial.print("LR: _");
            SerialBT.print("LR: _");
        }
    if (lateralLeftSensor > 500) {
            Serial.print("LL: #");
            SerialBT.print("LL: #");
        } else {
            Serial.print("LL: _");
            SerialBT.print("LL: _");
        }

    
    // Encoders (RPM)
    Serial.printf("L:%.1f R:%.1f RPM | ", 
                  encoderLeft.getRPM(), 
                  encoderRight.getRPM());
    SerialBT.printf("L:%.1f R:%.1f RPM | ", 
                  encoderLeft.getRPM(), 
                  encoderRight.getRPM());
    
    // Yaw do giroscópio
    Serial.printf("Yaw:%.1f | CntL:%ld CntR:%ld | Pts:%u", mpu.getYaw(),
                  encoderLeft.getCount(), encoderRight.getCount(),
                  trackMapper.getPointCount());
    SerialBT.printf("Yaw:%.1f | CntL:%ld CntR:%ld | Pts:%u", mpu.getYaw(),
                  encoderLeft.getCount(), encoderRight.getCount(),
                  trackMapper.getPointCount());

    Serial.println();
    SerialBT.println();

}

// ============================================================================
// FUNÇÕES DE COMUNICAÇÃO BLUETOOTH
// ============================================================================

void startCountdown() {
    SerialBT.println("[BT] Iniciando em 3 segundos...");
    Serial.println("[SISTEMA] Iniciando em 3 segundos...");
    for (int i = 3; i > 0; i--) {
        Serial.printf("[SISTEMA] %d...\n", i);
        SerialBT.printf("%d...\n", i);
        //digitalWrite(LED_STATUS, HIGH);
        //delay(500);
        //digitalWrite(LED_STATUS, LOW);
        delay(500);
    }
    Serial.println("[SISTEMA] GO!");
    SerialBT.println("[BT] GO!");
}

void processBluetoothCommands() {
    if (SerialBT.available()) {
        char cmd = SerialBT.read();
        
        switch (cmd) {
            case 'C':
            case 'c':
                // Comando de calibração
                if (currentState == STATE_IDLE) {
                    SerialBT.println("[BT] Iniciando calibracao...");
                    calibrateSensors();
                    SerialBT.println("[BT] Calibracao concluida!");
                } else {
                    SerialBT.println("[BT] Erro: Pare o robo primeiro (P)");
                }
                break;
                
            case 'S':
            case 's':
                // Comando de iniciar
                if (currentState == STATE_IDLE) {
                    if (qtrSensors.isCalibrated()) {
                        startCountdown();
                        currentState = STATE_RUNNING;
                        linePID.reset();
                    } else {
                        Serial.println("[ERRO] Calibre os sensores primeiro!");
                        SerialBT.println("[BT] Erro: Calibre primeiro (C)");
                    }
                } else {
                    SerialBT.println("[BT] Erro: Robo ja em execucao");
                }
                break;

            case 'T':
            case 't':
                // Comando de iniciar com mapeamento
                if (currentState == STATE_IDLE) {
                    if (qtrSensors.isCalibrated()) {
                        startCountdown();
                        currentState = STATE_MAPPING;
                        linePID.reset();
                        trackMapper.reset();
                    } else {
                        Serial.println("[ERRO] Calibre os sensores primeiro!");
                        SerialBT.println("[BT] Erro: Calibre primeiro (C)");
                    }
                } else {
                    SerialBT.println("[BT] Erro: Robo ja em execucao");
                }
                break;
                
            case 'P':
            case 'p':
                // Comando de parar
                motors.brake();
                currentState = STATE_IDLE;
                linePID.reset();
                Serial.println("[SISTEMA] Parado pelo usuario");
                SerialBT.println("[BT] Robo parado!");
                break;
                
            case 'M':
            case 'm':
                // Comando de mapa - envia o mapa da pista
                trackMapper.printMap(Serial);
                trackMapper.printMap(SerialBT);
                break;

            case 'D':
            case 'd':
                // Comando de debug - imprime informações
                printDebugInfo();
                break;
                
            default:
                // Ignora outros caracteres (como \n, \r)
                break;
        }
    }
}
