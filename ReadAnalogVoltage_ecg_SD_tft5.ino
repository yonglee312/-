


//#include <SPI.h>
#include <Wire.h>
//#include <Adafruit_GFX.h>
//#include <Adafruit_SSD1306.h>
//#include <Adafruit_SH110X.h>
#include <SPI.h>          // f.k. for Arduino-1.5.2
#include "Adafruit_GFX.h"// Hardware-specific library
#include <MCUFRIEND_kbv.h>
MCUFRIEND_kbv _display;

//#define _AVR_BOARD
#ifdef _AVR_BOARD
  #include <MsTimer2.h>
#else
  #include <DueTimer.h>
#endif

#include <SD.h>

#define BLACK   0x0000
#define BLUE    0x001F
#define RED     0xF800
#define GREEN   0x07E0
#define CYAN    0x07FF
#define MAGENTA 0xF81F
#define YELLOW  0xFFE0
#define WHITE   0xFFFF


// CS pin is pin 53,
const int chipSelect = 10;  //Set CS interface
int cnt = 0;
File dataFile;

int mm = 0;
int nn = 0;

int timer_10ms = 0;
int button_11 = 0;
int data_start_flag = 0;
int data_ecg = 0;
int data_time = 0;
int data_signal_p3 = 0;

int data_array_save_time = 0;
int data_ecg_array1[200] = {0};
int data_ecg_array2[200] = {0};
int data_signal_p3_array1[200] = {0};
int data_signal_p3_array2[200] = {0};
int data_array_count = 0;
int data_array_select = 0;
int data_array_save_flag = 0;


int data_led_flag = 0;

int data_ecg_display_array[200] = {0};
int data_ecg_display_array_flag = 0;
int data_ecg_display_array_limit = 0;
int data_ecg_display_array_limit_count = 0;

int gsw_IIR_filtering_data = 0;
int gsw_IIR_filtering_data2 = 0;
float lf_cal_mean_temp = 0;

    


#define gf_a2_0_norch 1.000000000000000
#define gf_a2_1_norch 1.681387272615379
#define gf_a2_2_norch 3.321400291050471
#define gf_a2_3_norch 2.871549444174787
#define gf_a2_4_norch 2.695715887612691
#define gf_a2_5_norch 1.103044997551158
#define gf_a2_6_norch 0.532075368312092

#define gf_b2_0_norch 0.729440722639083
#define gf_b2_1_norch 1.369316030695252
#define gf_b2_2_norch 3.045155050848545
#define gf_b2_3_norch 2.917349652950819
#define gf_b2_4_norch 3.045155050848544
#define gf_b2_5_norch 1.369316030695252
#define gf_b2_6_norch 0.729440722639083


#define gf_a2_0 1.000000000000000
#define gf_a2_1 -2.981591632968107
#define gf_a2_2 3.315062692949581
#define gf_a2_3 -2.015542497487672
#define gf_a2_4 1.015545081450321
#define gf_a2_5 -0.336086954388927
#define gf_a2_6 0.002618478370103

#define gf_b2_0 0.162767011233681
#define gf_b2_1 0.0
#define gf_b2_2 -0.488301033701043
#define gf_b2_3 0.0
#define gf_b2_4 0.488301033701043
#define gf_b2_5 0.0
#define gf_b2_6 -0.162767011233681



double gf_x_temp_osi[7] = {0};
double gf_y_temp_osi[7] = {0};
double gf_Y_z_osi = 0; 

double gf_x_temp_osi_norch[7] = {0};
double gf_y_temp_osi_norch[7] = {0};
double gf_Y_z_osi_norch = 0; 




#define SCREEN_WIDTH 128 // OLED display width, in pixels
#define SCREEN_HEIGHT 64 // OLED display height, in pixels

// Declaration for SSD1306 display connected using software SPI (default case):
//#define OLED_MOSI   9
//#define OLED_CLK   10
//#define OLED_DC    11
//#define OLED_CS    12
//#define OLED_RESET 13
//Adafruit_SSD1306 _display(SCREEN_WIDTH, SCREEN_HEIGHT,
//  OLED_MOSI, OLED_CLK, OLED_DC, OLED_RESET, OLED_CS);

//#define OLED_MOSI     10
//#define OLED_CLK      11
//#define OLED_DC       8
//#define OLED_RST      9
//#define OLED_CS       5
//
//// Create the OLED display
//Adafruit_SH1106G _display = Adafruit_SH1106G(128, 64,OLED_MOSI, OLED_CLK, OLED_DC, OLED_RST, OLED_CS);

const int ANALOG_INPUT_PIN = A0;
const int MIN_ANALOG_INPUT = 0;
const int MAX_ANALOG_INPUT = 4095;
//const int DELAY_LOOP_MS = 5; // change to slow down how often to read and graph value

int _circularBuffer[SCREEN_WIDTH]; //fast way to store values 
int _curWriteIndex = 0; // tracks where we are in the circular buffer
int _graphHeight = SCREEN_HEIGHT;

int adc_data0 = 0;
int adc_data1 = 0;
int adc_data_raw = 0;

int adc_data0_display = 0;
int adc_data1_display = 0;

int file_count = 0;
char save_file_name[10];
File root;

void setup() {
   char buffer_name[10];
    
  // put your setup code here, to run once:
  Serial.begin(115200);
//  pinMode(11, INPUT_PULLUP);
//  pinMode(12, INPUT_PULLUP);

  pinMode(2, OUTPUT);
  pinMode(3, OUTPUT);
  
//  pinMode(4, INPUT);
//  pinMode(5, INPUT);



//  if(!_display.begin(SSD1306_SWITCHCAPVCC)) {
//  if(!_display.begin(0, true)) {
//    Serial.println(F("SSD1306 allocation failed"));
//    for(;;); // Don't proceed, loop forever
//  }
    uint16_t ID = _display.readID(); //
    Serial.print("ID = 0x");
    Serial.println(ID, HEX);
    if (ID == 0xD3D3) 
      ID = 0x9481; // write-only shield
    _display.begin(ID);
  
  Serial.print("Initializing SD card...");  //Serial port output data
//  if (!SD.begin(chipSelect)) {  //If communication from the CS port fails with the SD card, the serial port outputs information: Card failed, or not present
    if (!SD.begin(chipSelect, 11, 12, 13)) {
    Serial.println("Card failed, or not present");
    for(;;); // Don't proceed, loop forever
    return;
  }
  Serial.println("card initialized.");

  root = SD.open("/");  
  file_count = dataFile_count_fun(root);
  root.close();

//  file_count = 10;
  Serial.print("file_count : ");
  Serial.println(file_count);
  file_count = file_count + 1;
  itoa(file_count, buffer_name, 10);
   
//  Serial.print("buffer_name : ");
//  Serial.println(buffer_name);

  if(file_count < 10)
  {  
    strcpy(save_file_name, "RAW00");
    strcat(save_file_name, buffer_name);
    strcat(save_file_name, ".txt");
  }
  else if(file_count < 100)
  {
    strcpy(save_file_name, "RAW0");
    strcat(save_file_name, buffer_name);
    strcat(save_file_name, ".txt");
  }
  else
  {
    strcpy(save_file_name, "RAW");
    strcat(save_file_name, buffer_name);
    strcat(save_file_name, ".txt");
  }
//  strcpy(save_file_name, "data");
//  strcat(save_file_name, buffer_name);
//  strcat(save_file_name, ".txt");
  Serial.print("save_file_name : ");
  Serial.println(save_file_name);
  

    _display.fillScreen(BLUE);
    delay(200); Serial.print("BLUE ");
    _display.fillScreen(RED);
    delay(200); Serial.print("RED ");
    _display.fillScreen(GREEN);
    delay(200); Serial.print("GREEN ");
    _display.fillScreen(CYAN);
    delay(200); Serial.print("CYAN ");
    _display.fillScreen(MAGENTA);
    delay(200); Serial.print("MAGENTA ");
    _display.fillScreen(YELLOW);
    delay(200); Serial.print("YELLOW ");
    _display.fillScreen(WHITE);
    delay(200); Serial.print("WHITE ");
    _display.fillScreen(BLACK);
    delay(200); Serial.println("black");
    
#ifdef _AVR_BOARD
    MsTimer2::set(5, myHandler); // 500ms period
    MsTimer2::start();
  Serial.println("avr timer set");

#else
    analogReadResolution(12);
    Timer3.attachInterrupt(myHandler);
    Timer3.start(5000); // Calls every 5ms
    Serial.println("due timer set");
#endif
//  digitalWrite(3, 1);delay(100);digitalWrite(3, 0);delay(100);
//  digitalWrite(3, 1);delay(100);digitalWrite(3, 0);delay(100);
//  digitalWrite(3, 1);delay(100);digitalWrite(3, 0);delay(100);
//  digitalWrite(3, 1);delay(100);digitalWrite(3, 0);delay(100);
//  digitalWrite(3, 1);delay(100);digitalWrite(3, 0);delay(100);
//        _display.clearDisplay();



    _display.setTextColor(YELLOW, BLACK);
    _display.setCursor(0, 1);
    _display.setTextSize(2);
    _display.println(save_file_name);
    _display.drawLine(0, 18, 240, 18, YELLOW);

  
    
  delay(1000);
  

}

void myHandler(){
//  timer_10ms = 1;

#ifdef _AVR_BOARD
    data_ecg = analogRead(8)*4;
    data_signal_p3 = analogRead(9)*4;
#else
    data_ecg = analogRead(8);
    data_signal_p3 = analogRead(9);
#endif

  if(data_array_select == 0)
  {
    data_ecg_array1[data_array_count] = data_ecg;
    data_signal_p3_array1[data_array_count] = data_signal_p3;    
  }
  else
  {
    data_ecg_array2[data_array_count] = data_ecg;
    data_signal_p3_array2[data_array_count] = data_signal_p3;
  }
  data_array_count++;

  if(data_array_count > 199)
  {
//    Serial.println(99);
    data_array_count = 0;
    if(data_array_select == 0)
    {
      data_array_select = 1;
    }
    else
    {
      data_array_select = 0;
    }
    data_array_save_flag = 1;
    
//    Serial.println(0);
  }
  

}

void loop() {
  // put your main code here, to run repeatedly:
  int draw_data_pixel = 0;
  int draw_data_pixel2 = 0;
  
  if(data_array_save_flag == 1)
  {
   
//    Serial.println(1);
    digitalWrite(3, 1);

    data_array_save_time = millis();
//    dataFile = SD.open("data01.txt", FILE_WRITE);  
    dataFile = SD.open(save_file_name, FILE_WRITE);      
    
//    Serial.println(save_file_name);
//    _display.clearDisplay();
    

    for(mm = 0;mm<200;mm++)
    {
      dataFile.print(data_array_save_time);
      dataFile.print(",");
      
      if(data_array_select == 0)
      {
        dataFile.print(data_ecg_array2[mm]);
        dataFile.print(",");
        dataFile.print(data_signal_p3_array2[mm]);
        dataFile.println("");  

        lf_cal_mean_temp = (float)data_ecg_array2[mm];

//        Serial.print(data_ecg_array2[mm]);
//        Serial.print(",");
//        Serial.print(data_signal_p3_array2[mm]);
//        Serial.println("");  
      }
      else
      {
        dataFile.print(data_ecg_array1[mm]);
        dataFile.print(",");
        dataFile.print(data_signal_p3_array1[mm]);
        dataFile.println("");   

        lf_cal_mean_temp = (float)data_ecg_array1[mm];

//        Serial.print(data_ecg_array1[mm]);
//        Serial.print(",");
//        Serial.print(data_signal_p3_array1[mm]);
//        Serial.println("");  
      }

      
      fintering_ecg_norch((double)(lf_cal_mean_temp));
      gsw_IIR_filtering_data = (int)gf_y_temp_osi_norch[0];
    
      fintering_ecg((double)(gsw_IIR_filtering_data));
      gsw_IIR_filtering_data2 = (int)gf_y_temp_osi[0]+2048;
      


      adc_data0 = adc_data1;
      adc_data1 = gsw_IIR_filtering_data2;
      _curWriteIndex = mm/2;
      
      data_ecg_display_array[mm] = gsw_IIR_filtering_data2;
      
        

    }
    digitalWrite(2, 0);
    digitalWrite(3, 0);
//      digitalWrite(2, data_array_select);
    dataFile.close();
    
    
    
//    Serial.println(3);
    data_array_save_flag = 0;
    data_ecg_display_array_flag = 1;
  }
//
//
  if(data_ecg_display_array_flag == 1)
  {

    
//    _display.fillScreen(BLACK);
//    _display.drawRect(5, 320, 0, 240, BLACK);

//    _display.fillRect(50, 100, 20, 40, WHITE);    delay(1000);
    _display.fillRect(0, 19, 220, 3200, BLACK);

    int draw_data_pixel_max = 0;
    int draw_data_pixel_min = 30000;
    
    for(mm = 0;mm<200-1;mm++)
    {
      draw_data_pixel = data_ecg_display_array[mm]/12;
      draw_data_pixel2 = data_ecg_display_array[mm+1]/12;

      if(draw_data_pixel > 320)
      {
        draw_data_pixel = 320;
      }
      else if(draw_data_pixel < 20)
      {
        draw_data_pixel = 20;
      }
      if(draw_data_pixel2 > 320)
      {
        draw_data_pixel2 = 320;
      }
      else if(draw_data_pixel2 < 20)
      {
        draw_data_pixel2 = 20;
      }

      if(draw_data_pixel_max < draw_data_pixel)
      {
        draw_data_pixel_max = draw_data_pixel;
      }
      if(draw_data_pixel_min > draw_data_pixel)
      {
        draw_data_pixel_min = draw_data_pixel;
      }
      
//      _display.drawPixel(mm,data_ecg_display_array[mm]/12,WHITE);
      _display.drawLine(mm, draw_data_pixel, mm+1, draw_data_pixel2, WHITE);
      _display.drawLine(mm, draw_data_pixel+1, mm+1, draw_data_pixel2, WHITE);
      _display.drawLine(mm, draw_data_pixel-1, mm+1, draw_data_pixel2, WHITE);
//      _display.drawLine(draw_data_pixel, mm, draw_data_pixel, mm+1, WHITE);
//      _display.drawLine(draw_data_pixel+1, mm, draw_data_pixel+1, mm+1, WHITE);
//      _display.drawLine(draw_data_pixel-1, mm, draw_data_pixel-1, mm+1, WHITE);
//        Serial.println(data_ecg_display_array[mm]);
    }
    Serial.print(draw_data_pixel_max);
    Serial.print(" ");
    Serial.println(draw_data_pixel_min);
    data_ecg_display_array_flag = 0;
    
  }


  
    
  
}




float cal_mean(int* num, int size) {
  int mm = 0;
  float sum_data = 0;

  for(mm = 0; mm<size; mm++) {
    sum_data = sum_data + (float)num[mm];
  }
  return sum_data/(float)size;
}


float cal_median_float(float x[], int n) {
  float temp = 0;
  int i = 0, j = 0;
  // the following two loops sort the array x in ascending order
  for(i=0; i<n-1; i++) {
    for(j=i+1; j<n; j++) {
      if(x[j] < x[i]) {
        // swap elements
        temp = x[i];
        x[i] = x[j];
        x[j] = temp;
      }
    }
  }

  if(n%2==0) {
    // if there is an even number of elements, return mean of the two elements in the middle
    return((x[n/2] + x[n/2 - 1]) / 2.0);
  } else {
    // else return the element in the middle
    return x[n/2];
  }
}

double fintering_ecg(double input_data) {
  int nn;

  for(nn = 6; nn> 0; nn--) {
    gf_x_temp_osi[nn] = gf_x_temp_osi[nn-1];
    gf_y_temp_osi[nn] = gf_y_temp_osi[nn-1];

  }
  gf_x_temp_osi[0] = (double)input_data;


  gf_Y_z_osi = 0;

  gf_Y_z_osi = gf_Y_z_osi + gf_b2_0*(double)(gf_x_temp_osi[0]);
  gf_Y_z_osi = gf_Y_z_osi + gf_b2_1*(double)(gf_x_temp_osi[1]);
  gf_Y_z_osi = gf_Y_z_osi + gf_b2_2*(double)(gf_x_temp_osi[2]);
  gf_Y_z_osi = gf_Y_z_osi + gf_b2_3*(double)(gf_x_temp_osi[3]);
  gf_Y_z_osi = gf_Y_z_osi + gf_b2_4*(double)(gf_x_temp_osi[4]);
  gf_Y_z_osi = gf_Y_z_osi + gf_b2_5*(double)(gf_x_temp_osi[5]);
  gf_Y_z_osi = gf_Y_z_osi + gf_b2_6*(double)(gf_x_temp_osi[6]);

  gf_Y_z_osi = gf_Y_z_osi - gf_a2_1*(double)(gf_y_temp_osi[1]);
  gf_Y_z_osi = gf_Y_z_osi - gf_a2_2*(double)(gf_y_temp_osi[2]);
  gf_Y_z_osi = gf_Y_z_osi - gf_a2_3*(double)(gf_y_temp_osi[3]);
  gf_Y_z_osi = gf_Y_z_osi - gf_a2_4*(double)(gf_y_temp_osi[4]);
  gf_Y_z_osi = gf_Y_z_osi - gf_a2_5*(double)(gf_y_temp_osi[5]);
  gf_Y_z_osi = gf_Y_z_osi - gf_a2_6*(double)(gf_y_temp_osi[6]);

  gf_y_temp_osi[0] = gf_Y_z_osi;
//    gf_y_temp_osi[0] = (float)(gf_Y_z_osi);
//    gf_y_temp_osi[0] = (double)(gf_Y_z_osi);

  return (double)(gf_Y_z_osi);
}


double fintering_ecg_norch(double input_data) {
  int nn;

  for(nn = 6; nn> 0; nn--) {
    gf_x_temp_osi_norch[nn] = gf_x_temp_osi_norch[nn-1];
    gf_y_temp_osi_norch[nn] = gf_y_temp_osi_norch[nn-1];

  }
  gf_x_temp_osi_norch[0] = (double)input_data;


  gf_Y_z_osi_norch = 0;
  
  gf_Y_z_osi_norch = gf_Y_z_osi_norch + gf_b2_0_norch*(double)(gf_x_temp_osi_norch[0]);
  gf_Y_z_osi_norch = gf_Y_z_osi_norch + gf_b2_1_norch*(double)(gf_x_temp_osi_norch[1]);
  gf_Y_z_osi_norch = gf_Y_z_osi_norch + gf_b2_2_norch*(double)(gf_x_temp_osi_norch[2]);
  gf_Y_z_osi_norch = gf_Y_z_osi_norch + gf_b2_3_norch*(double)(gf_x_temp_osi_norch[3]);
  gf_Y_z_osi_norch = gf_Y_z_osi_norch + gf_b2_4_norch*(double)(gf_x_temp_osi_norch[4]);
  gf_Y_z_osi_norch = gf_Y_z_osi_norch + gf_b2_5_norch*(double)(gf_x_temp_osi_norch[5]);
  gf_Y_z_osi_norch = gf_Y_z_osi_norch + gf_b2_6_norch*(double)(gf_x_temp_osi_norch[6]);

  gf_Y_z_osi_norch = gf_Y_z_osi_norch - gf_a2_1_norch*(double)(gf_y_temp_osi_norch[1]);
  gf_Y_z_osi_norch = gf_Y_z_osi_norch - gf_a2_2_norch*(double)(gf_y_temp_osi_norch[2]);
  gf_Y_z_osi_norch = gf_Y_z_osi_norch - gf_a2_3_norch*(double)(gf_y_temp_osi_norch[3]);
  gf_Y_z_osi_norch = gf_Y_z_osi_norch - gf_a2_4_norch*(double)(gf_y_temp_osi_norch[4]);
  gf_Y_z_osi_norch = gf_Y_z_osi_norch - gf_a2_5_norch*(double)(gf_y_temp_osi_norch[5]);
  gf_Y_z_osi_norch = gf_Y_z_osi_norch - gf_a2_6_norch*(double)(gf_y_temp_osi_norch[6]);

  gf_y_temp_osi_norch[0] = gf_Y_z_osi_norch;
//    gf_y_temp_osi[0] = (float)(gf_Y_z_osi);
//    gf_y_temp_osi[0] = (double)(gf_Y_z_osi);

  return (double)(gf_Y_z_osi_norch);
}





float map_float(long x, long in_min, long in_max, long out_min, long out_max) {
  float temp1 = 0;
  float temp2 = 0;
  temp1 = (float)( (x - in_min) * (out_max - out_min) );
  temp2 = (float)( (in_max - in_min) + out_min );
  return temp1/temp2;
}



//void printDirectory(File dir, int numTabs) {
int dataFile_count_fun(File dir) {
  
  char file_name_temp[10] = {0};
  char file_name_temp_num[5] = {0};
  int num1;
  int file_total_count = 0;
  
  // Begin at the start of the directory
  dir.rewindDirectory();
  
  while(true) {
     File entry =  dir.openNextFile();

     Serial.print(entry);
     Serial.print(" ");

       if (! entry) {
         // no more files
         Serial.print("break, file_total_count : ");
         Serial.println(file_total_count);
         return file_total_count;
         break;
       }
       
       Serial.print(entry.name());
       Serial.print(" ");
  
       strcpy(file_name_temp, entry.name());
      
       Serial.print(file_name_temp);
       Serial.print(" ");
  
      file_name_temp_num[0] = file_name_temp[3];
      file_name_temp_num[1] = file_name_temp[4];
      file_name_temp_num[2] = file_name_temp[5];
      
       Serial.print(file_name_temp_num);
       Serial.print(" ");
      num1 = atoi(file_name_temp_num);
       Serial.println(num1);
        
       file_total_count = num1;
       
       entry.close();

     
   }
}
