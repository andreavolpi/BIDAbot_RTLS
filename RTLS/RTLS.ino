// definizioni e variabili RTLS
#define MAXsamples  10                       // campioni nell'array scorrevole che contiene le ultime MAXsamples acquisizioni
#define MAXwaypoint 10                       // massimo numero di waypoint da raggiungere
#define RTLSfilter_x 1000                    // distanza in mm tra valore acquisito x e media per scartare lettura 
#define RTLSfilter_y 1000                    // distanza in mm tra valore acquisito y e media per scartare lettura 
#define status_int 800                       // intervallo invio stato sistema in ms
#define pigreco    3.14159265358979323846    // pi greco per conversioni angoli 
#define ukt_max    2000                      // massimo valore output del PID simmetrico rispetto a 0 [-ukt_max, +ukt_max]
#define gainstep   0.05                      // step variazione guadagno con telecomando
#define targetstep 0.50                      // step variazione coordinate target con telecomando
#define MAXspeed   1500                      // massima velocità in RPM dei motori
#define MINspeed   600                       // minima  velocità in RPM dei motori
#define AutoBlink  850                       // lampeggio LED torretta luminosa
#define Calibratime 10000                    // tempo per la calibrazione

byte QualityThreshold = 0;                   // soglia minima della qualità del segnale RTLS per conisiderare valide le coordinate acquisite [0 - 100]
unsigned long int RTLS_polling_int  = 110;   // intervallo in millisecondi di acquisizione posizione RTLS
unsigned long int RTLS_position_int = 2500;  // intervallo in millisecondi di calcolo posizione RTLS
byte MAXsamples1 = MAXsamples;               // campioni nell'array scorrevole che contiene le ultime MAXsamples acquisizioni

unsigned long int x_rtls [MAXsamples] = {0};   // array di coordinate del sensore RTLS in millimetri
unsigned long int y_rtls [MAXsamples] = {0};
byte q_rtls [MAXsamples] = {0};                // array di indice qualità del sensore RTLS
unsigned long int x_mm;                        // coordinate del sensore RTLS in millimetri 
unsigned long int y_mm;
unsigned long int x_avg;                        // coordinate del sensore RTLS medie in millimetri 
unsigned long int y_avg;
double x_m;                                     // coordinate del sensore RTLS in metri 
double y_m; 
unsigned int quality;
unsigned int num_samples = 0;                       // numero di campioni durante il calcolo della media in calibrazione
unsigned int scarti_x = 0;
unsigned int scarti_y = 0;

bool RTLSpolling = 0;            // attiva calcolo posizione e algoritmo di guida
bool RTLSpresent = 0;
bool AutoDrive = 0;              // attiva guida e motori verso target (0 = manuale, 1 = attiva motori verso target)
bool reset_position = 0;         // attiva calibrazione RTLS
unsigned long previousMillis1;   // acquisizione posizione RTLS per riempire array media mobile
unsigned long previousMillis2;   // calcolo posizione come media dell'array
unsigned long previousMillis3;   // invio stato del sistema
unsigned long PreviousMillis11;  // per calibrazione RTLS
unsigned long PreviousMillis12;  // per calibrazione RTLS

byte message[] = {0x02, 0x00};   //comando dwm_pos_get 0x02 lunghezza 0x00
byte position[18];
byte position1[18];
unsigned int sample_cnt = 0;
byte serial_command = 0;
int i = 0;

void setup() {

  // Inizializzazione comunicazione seriale
  Serial3.begin(115200);    // UART communication to Decawave DWM1000 RTLS Module
  delay(100);

  // Inizializzazione modulo RTLS Decawave
  Serial3.write(message, sizeof(message));
  Serial3.flush();
  delay(100);
  for(i=0; i<18; i++)  position[i] = 0;
  i = 0;  
  while (Serial3.available()) {
    position[i] = Serial3.read();
    i++;
    if (i >= 18) break;
  }

  if ((position[0] == 0x40) && (position[2] == 0x00) && (position[4] == 0x0D)) {
    RTLSpresent = 1;  
  }
  else {
    RTLSpresent = 0;
  }
  delay(100);


  // settaggio variabili per inizio calibrazione RTLS
  reset_position = 0;       // calibrazione RTLS
  sample_cnt = 0;
  num_samples = 0;
  x_avg = 0;
  y_avg = 0;
  PreviousMillis11 = millis();
  PreviousMillis12 = millis();
  previousMillis1  = millis();     // acquisizione posizione RTLS per riempire array media mobile
  previousMillis2  = millis();     // calcolo posizione come media dell'array



}

void loop() {

  // routine calibrazione RTLS (a robot fermo)

  if (reset_position && RTLSpresent) {
    
    if ((millis() - PreviousMillis11) < Calibratime) {
      RTLSpolling = 0;
      
      if ((millis() - PreviousMillis12) > RTLS_polling_int) {
        PreviousMillis12 = millis();
        //Serial3.flush();
        Serial3.write(message, sizeof(message));      // RTLS connesso a UART3
        //Serial3.flush();
        delay(10);                                     // in teoria ci voigliono 1.5 ms per trasmettere 18 byte
        for(i=0; i<18; i++)  position[i] = 0;
        i = 0;
        while (Serial3.available()) {
          position[i] = Serial3.read();
          i++;
          if (i >= 18) break;
          
        }
        if ((position[0] == 0x40) && (position[2] == 0x00) && (position[4] == 0x0D)) {
          x_rtls[sample_cnt] = position[5]  + (position[6]<<8)  + (position[7]<<16)  + (position[8]<<24);
          y_rtls[sample_cnt] = position[9]  + (position[10]<<8) + (position[11]<<16) + (position[12]<<24);
          q_rtls[sample_cnt] = position[17];
        }

        x_avg = x_avg + x_rtls[sample_cnt];
        y_avg = y_avg + y_rtls[sample_cnt];
        num_samples++;
        sample_cnt++;            
        if (sample_cnt >= MAXsamples) {
          sample_cnt = 0;
         
        }

      }
      
    }
    else {        // se è trascorso un tempo pari a Calibratime termino la calibrazione e determino coordinate medie
      
      x_avg = x_avg / num_samples;
      y_avg = y_avg / num_samples;
      RTLSpolling = 1;
      reset_position = 0;
      sample_cnt = 0;
      num_samples = 0;
      scarti_x = 0;
      scarti_y = 0;

    }

  }


  // Funzione di acquisizione coordinate RTLS
  if (((millis() - previousMillis1) > RTLS_polling_int) && RTLSpresent && RTLSpolling && (reset_position == 0)) {

    previousMillis1 = millis();

    // acquisizione coordinate dai moduli RTLS (media mobile su MAXsamples acquisizioni)

    Serial3.write(message, sizeof(message));      // RTLS connesso a UART3
    //Serial3.flush();
    delay(10);                                     // in teoria ci voigliono 1.5 ms per trasmettere 18 byte
    for(i=0; i<18; i++)  position[i] = 0;
    i = 0;
    while (Serial3.available()) {
      position[i] = Serial3.read();
      i++;
      if (i >= 18) break;
    }
    if ((position[0] == 0x40) && (position[2] == 0x00) && (position[4] == 0x0D)) {
      x_rtls[sample_cnt] = position[5]  + (position[6]<<8)  + (position[7]<<16)  + (position[8]<<24);
      y_rtls[sample_cnt] = position[9]  + (position[10]<<8) + (position[11]<<16) + (position[12]<<24);
      q_rtls[sample_cnt] = position[17];
    }

    sample_cnt++;
    if (sample_cnt >= MAXsamples) sample_cnt = 0;
   
  }

  // Funzione di calcolo posizione come media dell'array e calcolo rotta per guida e controllo motori con PID

  if (((millis() - previousMillis2) > RTLS_position_int) && RTLSpresent && RTLSpolling && (reset_position == 0)) {

    previousMillis2 = millis();

    x_mm = 0;
    y_mm = 0;
    quality = 0;

    // sommo gli tutti i campioni dell'array per poi fare la media
    // se un valore x_rtls [i] si discosta dal valore medio x_avg più di RTLSfilter allora lo sostituisco con il valore medio
    // se non è stata finita la calibrazione x_avg = 0 allora faccio solita somma x_mm = x_mm + x_rtls [i]



    for (i = 0; i < MAXsamples; i++) {
      if (abs(x_rtls[i] - x_avg) < RTLSfilter_x)  x_mm = x_mm + x_rtls[i];
      else {
        x_mm = x_mm + x_avg;
        scarti_x++;
      }

      if (abs(y_rtls[i] - y_avg) < RTLSfilter_y)  y_mm = y_mm + y_rtls[i];
      else {
        y_mm = y_mm + y_avg;
        scarti_y++;
      }

      quality = quality + q_rtls[i];
    }
    
    x_avg = x_mm / MAXsamples;      // aggiorno le coordinate medie alla fine di ogni lettura RTLS
    y_avg = y_mm / MAXsamples;


    // trasformo le coordinate in metri e divido per il numero di campioni
    x_m = (x_mm / MAXsamples)/1000.0;
    y_m = (y_mm / MAXsamples)/1000.0;
    quality = quality / MAXsamples;

  }
}

