#include <Bluepad32.h>

#include "SPI.h"
#include <RF24.h>


 int16_t Virtual_Throttle = 0.0;
int16_t Throttle;
 unsigned long ultimulTimpUpdate = 0;   
const unsigned long intervalUpdate = 20;

 bool Safety_On_Value=0;
 bool Old_Safety_On_Value=0;
int16_t Trim_Up_Down=0;
int16_t Trim_Left_Right=0;

uint8_t stareVecheDpad = 0;

ControllerPtr myControllers[BP32_MAX_GAMEPADS];

// Pinii care tocmai au funcționat în testul tău
#define CE_PIN  4
#define CSN_PIN 22

RF24 radio(CE_PIN, CSN_PIN);

// Structura exactă folosită la test și receiver
struct date {
  int16_t Roll;
  int16_t Pitch;
  int16_t Yaw;
 int16_t Throttle;
  int16_t TrimPitch;
  int16_t TrimYaw;
};

const byte address[6] = "00001";

// Coada FreeRTOS pentru transfer securizat între Core 0 și Core 1
QueueHandle_t nrfQueue;

// --- TASK CORE 1: Se ocupă DOAR de nRF24 ---
void nrfTransmissionTask(void * pvParameters) {
  // Configurare nRF24 exact ca în testul tău de succes

  if (!radio.begin()) {
    Serial.println("Eroare: nRF24 nu răspunde pe Core 1!");

  }
  
  radio.setAutoAck(false);          
  radio.setDataRate(RF24_250KBPS);
  radio.setPayloadSize(sizeof(date)); 
  radio.setChannel(108);            
  radio.setPALevel(RF24_PA_MAX);    
  radio.openWritingPipe(address);
  radio.stopListening();

  date dataToSend;

  for(;;) {
    // Așteaptă pachete noi din coadă de la Core 0
    if (xQueueReceive(nrfQueue, &dataToSend, portMAX_DELAY) == pdPASS) {
      // Trimite prin SPI pe Core 1
      radio.write(&dataToSend, sizeof(date));
    }
  }
}

void onConnectedController(ControllerPtr ctl) {
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (myControllers[i] == nullptr) {
      Serial.printf("CALLBACK: Controller conectat, index=%d\n", i);
      myControllers[i] = ctl;
      break;
    }
  }
}

void onDisconnectedController(ControllerPtr ctl) {
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (myControllers[i] == ctl) {
      Serial.printf("CALLBACK: Controller deconectat de la index=%d\n", i);
      myControllers[i] = nullptr;
      break;
    }
  }
}

// --- EVENIMENT CORE 0: Se execută asincron când controllerul trimite date ---
void processGamepad(ControllerPtr ctl) {
  date freshData;
  


//--------------Safety---------------
    if (ctl->b()) 
       Safety_On_Value=1;
    
    else 
        Safety_On_Value=0;
       
    
    PlaySafetyRumble(ctl);
    Old_Safety_On_Value=Safety_On_Value;


//-----------------Trim-------------------

    uint8_t dpadCurent = ctl->dpad();


    if (dpadCurent != 0 && stareVecheDpad == 0) 
        TrimFunction(ctl);

    
    stareVecheDpad = dpadCurent;

//-------------Throttle-------------------


if(Safety_On_Value==1)
{
ActualizeazaThrottleLin(ctl);
Throttle=Virtual_Throttle;
}
else
Throttle=0;

//------------Afisare---------------------
//dumpGamepad(ctl);


  freshData.Roll     = ctl->axisRX();
  freshData.Pitch    = ctl->axisRY();
  freshData.Yaw      = ctl->axisX();
  freshData.Throttle = Throttle;
  freshData.TrimPitch=Trim_Up_Down;
  freshData.TrimYaw=Trim_Left_Right;

  // Trimitem pachetul în coadă către Core 1. Dacă e plină, o suprascriem (vrem doar ultimele coordonate)
  xQueueOverwrite(nrfQueue, &freshData);
  
  // Debug opțional pe ESP32 ca să vezi ce citește din controller
  Serial.printf("Citit -> Roll:%4d | Pitch:%4d | Yaw:%4d |Throttle %4d%% | TrimUPDown %4d |TrimLR %4d\n", 
  freshData.Roll,
   freshData.Pitch, 
   freshData.Yaw,
   freshData.Throttle,
   freshData.TrimPitch,
   freshData.TrimYaw);
}

void PlaySafetyRumble(ControllerPtr ctl) 
{
   
    if ((Safety_On_Value ^ Old_Safety_On_Value) == 1) 
    {
        ctl->playDualRumble(0, 250, 0x80, 0x40);
    }
}

void TrimFunction(ControllerPtr ctl)
{


    if (ctl->dpad()==0x01) //Trim Down
    {
       Trim_Up_Down++;
       if(Trim_Up_Down>5)
        Trim_Up_Down=5;
        ctl->playDualRumble(0 , 250, 0x80,0x40);
    }

 if (ctl->dpad()==0x02) //Trim Up
    {
       Trim_Up_Down--;
       if(Trim_Up_Down<-5)
        Trim_Up_Down=-5;
        ctl->playDualRumble(0 , 250, 0x80,0x40);
    }
   

    if (ctl->dpad()==0x04) //Trim Right
    {
       Trim_Left_Right--;
       if(Trim_Left_Right<-5)
        Trim_Left_Right=-5;
        ctl->playDualRumble(0 , 250, 0x80,0x40);
    }
   
   
    if (ctl->dpad()==0x08) //Trim Left
    {
       Trim_Left_Right++;
       if(Trim_Left_Right>5)
        Trim_Left_Right=5;
        ctl->playDualRumble(0 , 250, 0x80,0x40);
    }
   

}

void ActualizeazaThrottleLin(ControllerPtr ctl) {
    unsigned long timpCurent = millis();

    int valoareThrottleBrut = ctl->throttle(); 
    int valoareBrakeBrut = ctl->brake();       

    if (timpCurent - ultimulTimpUpdate >= intervalUpdate) {
        ultimulTimpUpdate = timpCurent;

        // INCREMENTARE (Full apasat = 0 la 100% in fix 3 secunde)
        if (valoareThrottleBrut > 40) { 
            float inputNormalizat = valoareThrottleBrut / 1023.0;
            
            // Folosim factorul de 0.6667 pentru calibrarea la 3 secunde
            float factorCrestere = (inputNormalizat * inputNormalizat) * 7; 
            
            Virtual_Throttle += factorCrestere;
        }

        // DECREMENTARE (Full apasat = 100% la 0 in fix 3 secunde)
        if (valoareBrakeBrut > 40) {
            float inputNormalizat = valoareBrakeBrut / 1023.0;
            
            float factorScadere = (inputNormalizat * inputNormalizat) * 7; 
            
            Virtual_Throttle -= factorScadere;
        }

        // LIMITARE STRICTĂ (0 - 100%)
        if (Virtual_Throttle > 100.0) Virtual_Throttle = 100.0;
        if (Virtual_Throttle < 0.0)   Virtual_Throttle = 0.0;

    
    }
}

void processControllers() {
  for (auto myController : myControllers) {
    if (myController && myController->isConnected() && myController->hasData()) {
      if (myController->isGamepad()) {
        processGamepad(myController);
      }
    }
  }
}

void setup() {
  Serial.begin(115200);

  // 1. Inițializare SPI hardware pe pinii de succes din test
  SPI.begin(18, 19, 23, CSN_PIN); 

  // 2. OBLIGATORIU PRIMA LINIE: Eliberăm memoria RAM (Rezolvă eroarea "Failed to create virtual device")
  BP32.enableVirtualDevice(false);

  // 3. Inițializăm Bluepad32 pe Core 0
  BP32.setup(&onConnectedController, &onDisconnectedController);

  // 4. Creăm coada pentru 1 pachet de tip 'date'
  nrfQueue = xQueueCreate(1, sizeof(date));

  // 5. Lansăm Task-ul radio pe Core 1
  xTaskCreatePinnedToCore(
    nrfTransmissionTask,   
    "nrfTask",             
    4096,                  
    NULL,                  
    2,                     // Prioritate ridicată pentru nRF24
    NULL,                  
    1                      // Core 1 (APP_CPU)
  );

  Serial.println("Sistem hibrid Dual-Core gata. Aștept conexiunea DualShock 4...");
}

void loop() {
  // loop() rulează curat și oferă prioritate procesării Bluetooth
  bool dataUpdated = BP32.update();
  if (dataUpdated) {
    processControllers();
  }
  
  // Lăsăm procesorul să respire 1 milisecundă pentru housekeeping
  vTaskDelay(pdMS_TO_TICKS(1)); 
}