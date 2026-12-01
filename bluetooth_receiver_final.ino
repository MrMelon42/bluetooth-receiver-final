//libraries
#include "AudioTools.h"
#include "BluetoothA2DPSink.h"
#include <TFT_eSPI.h>
#include <arduinoFFT.h>

//display pinouts
#define TFT_MOSI 23
#define TFT_SCLK 18
#define TFT_CS   5
#define TFT_DC   16
#define TFT_RST  17

//button pinouts
#define PLAY_BTN 26
#define NEXT_BTN 27
#define PREV_BTN 14

//vol pot pinout
#define VOL_POT 34

//fft vars
#define SAMPLES 512
#define SAMPLING_FREQ 44100
#define AMPLITUDE 1000
#define NUM_BANDS 8

//new song animation vars
volatile bool showPopup = false;
volatile bool newSongDetected = false;

unsigned long popupStart = 0;
String lastSongTitle = "";
float spinAngle = 0;
//popup scrolling text vars
int popupScrollX = 0;
int popupArtistScrollX = 0;

int popupTitleWidth = 0;
int popupArtistWidth = 0;

//bool for triggering fft algorithm
volatile bool fftReady = false;

//sample storage
float vReal[SAMPLES];
float vImag[SAMPLES];
unsigned int sampling_period_us;

//display bands arrays
int spectrumBars[NUM_BANDS];
int prevBars[NUM_BANDS];
int displayedBars[NUM_BANDS];
int peakBars[NUM_BANDS];

//bool for play/pause button
bool isPlaying = true;

int connectionState = -1;

//scroll text vars
int titleScrollX = 0;
int artistScrollX = 0;

int titleWidth = 0;
int artistWidth = 0;

unsigned long lastScroll = 0;

//metadata
String songTitle = "";
String artistName = "";

//objects
TFT_eSPI tft = TFT_eSPI();
TFT_eSprite metadataTextbox = TFT_eSprite(&tft);
TFT_eSprite popupSprite = TFT_eSprite(&tft);
BluetoothA2DPSink a2dp_sink;
ArduinoFFT<float> FFT = ArduinoFFT<float>(vReal, vImag, SAMPLES, SAMPLING_FREQ);

//song/artist call
void avrc_metadata_callback(uint8_t id, const uint8_t *text) {
  String data = String((char*)text);

  switch(id) {
    case ESP_AVRC_MD_ATTR_TITLE:
      songTitle = data;
      titleWidth = metadataTextbox.textWidth(songTitle);

      if(songTitle != lastSongTitle){
          newSongDetected = true;   // flag only
          lastSongTitle = songTitle;
      }

      break;

    case ESP_AVRC_MD_ATTR_ARTIST:
      artistName = data;
      artistWidth = metadataTextbox.textWidth(artistName);

      break;
  }
}

//audio sampling
void audio_data_callback(const uint8_t *data, uint32_t length) {

    int16_t *audio = (int16_t*)data;
    int samples = min(SAMPLES, (int)(length / 2));

    for(int i=0;i<samples;i++){
        vReal[i] = audio[i];
        vImag[i] = 0;
    }

    for(int i=samples;i<SAMPLES;i++){
        vReal[i] = 0;
        vImag[i] = 0;
    }

    fftReady = true;
}

void setup() {
  //serial init
  Serial.begin(115200);
  //pin init
  pinMode(PLAY_BTN, INPUT_PULLUP);
  pinMode(NEXT_BTN, INPUT_PULLUP);
  pinMode(PREV_BTN, INPUT_PULLUP); 
  pinMode(VOL_POT, INPUT);

  //display init + start up text
  tft.init();
  tft.setTextDatum(MC_DATUM);
  tft.setRotation(0);
  tft.setTextSize(2);
  tft.setTextColor(TFT_WHITE);
  tft.fillRect(0,0,240,240,TFT_BLACK);
  tft.setCursor(8,110);
  tft.print("Ze bluetooth device is ready to pair.");

  //metadata sprite init
  metadataTextbox.createSprite(240,45);
  metadataTextbox.setTextSize(2);
  metadataTextbox.setTextColor(TFT_WHITE);
  metadataTextbox.setTextWrap(false);
  metadataTextbox.drawFastHLine(0, 22, 240, TFT_WHITE);

  //new song popup sprite init
  popupSprite.setColorDepth(16);

  if(!popupSprite.createSprite(240,120)){
  Serial.println("Popup sprite allocation failed!");
  }
  popupSprite.setTextWrap(false);
  popupSprite.setTextDatum(MC_DATUM);

  //metadata fetch
  a2dp_sink.set_avrc_metadata_callback(avrc_metadata_callback);
  a2dp_sink.set_avrc_metadata_attribute_mask(
    ESP_AVRC_MD_ATTR_TITLE | ESP_AVRC_MD_ATTR_ARTIST
);

  i2s_pin_config_t my_pins = {
    .bck_io_num = 25,
    .ws_io_num = 32,
    .data_out_num = 33,
    .data_in_num = I2S_PIN_NO_CHANGE
  };

//connection status check
  a2dp_sink.set_on_connection_state_changed([](esp_a2d_connection_state_t state, void*) {

    if(state == connectionState) return;   // prevent redraw spam
    connectionState = state;

    Serial.print("Connection state: ");
    Serial.println(state);

    tft.fillScreen(TFT_BLACK);

    switch (state) {

    case ESP_A2D_CONNECTION_STATE_DISCONNECTED:
        tft.setCursor(8,110);
        tft.print("Ze bluetooth device is ready to pair.");
        break;

    case ESP_A2D_CONNECTION_STATE_CONNECTING:
        tft.setCursor(50,115);
        tft.print("Connecting...");
        break;

    case ESP_A2D_CONNECTION_STATE_CONNECTED:
        // just clear screen
        break;
    }
});

  a2dp_sink.set_on_audio_state_changed([](esp_a2d_audio_state_t state, void*) {

    if(state == ESP_A2D_AUDIO_STATE_STARTED){
        isPlaying = true;
    }

    if(state == ESP_A2D_AUDIO_STATE_STOPPED){
        isPlaying = false;
    }

  });
  
  sampling_period_us = round(1000000 * (1.0 / SAMPLING_FREQ));
  a2dp_sink.set_stream_reader(audio_data_callback, true);

  a2dp_sink.set_pin_config(my_pins);
  a2dp_sink.start("Subaru Forester");
}

void loop() {
  //vol pot check static 
  static int lastVolume = -1; 
  int potValue = 0; 
  // average 5 readings to remove jitter 
  for(int i = 0; i < 5; i++){ 
    potValue += analogRead(VOL_POT); 
  } 
  
  potValue /= 5; 
  
  int volume = map(potValue, 0, 4095, 0, 127); 

  if(abs(volume - lastVolume) > 2){ // prevents jitter 
    a2dp_sink.set_volume(volume); lastVolume = volume; 
  }
  //checks for new song detected then jumps to showPopup-based conditional
  if(newSongDetected){
  newSongDetected = false;

  showPopup = true;
  popupStart = millis();
  spinAngle = 0;

  popupTitleWidth = popupSprite.textWidth(songTitle);
  popupArtistWidth = popupSprite.textWidth(artistName);

  popupScrollX = 0;
  popupArtistScrollX = 0;

  tft.fillScreen(TFT_BLACK);
}

  //device has connected
  if (connectionState == 2) {

      //button functions
  if(digitalRead(PLAY_BTN) == LOW){

    delay(200); 

      if(isPlaying){
        a2dp_sink.pause();
        isPlaying = false;
        }
      else{
        a2dp_sink.play();
        isPlaying = true;
      }
  }

  if(digitalRead(NEXT_BTN) == LOW){
    a2dp_sink.next();
    delay(200);
  }

  if(digitalRead(PREV_BTN) == LOW){
    a2dp_sink.previous();
    delay(200);
  }

    if(showPopup){

    drawSongPopup();

      if(millis() - popupStart > 3000){
        showPopup = false;
        tft.fillScreen(TFT_BLACK);
      }
    }
    else{

    if(fftReady){

      fftReady = false;

      float mean = 0;

      for(int i = 0; i < SAMPLES; i++){
        mean += vReal[i];
      }

      mean /= SAMPLES;

      for(int i = 0; i < SAMPLES; i++){
        vReal[i] -= mean;
      }

        FFT.windowing(vReal, SAMPLES, FFT_WIN_TYP_HAMMING, FFT_FORWARD);
        FFT.compute(vReal, vImag, SAMPLES, FFT_FORWARD);
        FFT.complexToMagnitude(vReal, vImag, SAMPLES);

        int bandLimits[9] = 
          {
            4,
            8,
            16,
            32,
            64,
            96,
            135,
            182,
            256
          };

    for(int i=0;i<NUM_BANDS;i++){

        float sum = 0;

        for(int j = bandLimits[i]; j < bandLimits[i+1]; j++){
            sum += vReal[j] * vReal[j];
        }

        float rms = sqrt(sum / (bandLimits[i+1] - bandLimits[i]));

        spectrumBars[i] = rms / 50;

        //individual frequency bin boosts (help)
        if(i == 0) spectrumBars[i] *= 0.25; //very low end (hpf)
        if(i == 1) spectrumBars[i] *= 0.3; //low 
        if(i == 2) spectrumBars[i] *= 0.4; //low but not low mids yet
        if(i == 3) spectrumBars[i] *= 1.2; //low mids
        if(i == 4) spectrumBars[i] *= 1.7; //who knows atp
        if(i == 5) spectrumBars[i] *= 8.0; //high mids
        if(i == 6) spectrumBars[i] *= 8.0; //highs
        if(i == 7) spectrumBars[i] *= 1.4; //mostly noise

        if(spectrumBars[i] > 100) spectrumBars[i] = 100; //height limit
    }
  }
    updateTitleAndArtist();
    drawSpectrum();
  }
}
}
//update screen with scrolling text 
void updateTitleAndArtist(){

  if (millis() - lastScroll > 40) {

    lastScroll = millis();

    // clear sprite
    metadataTextbox.fillSprite(TFT_BLACK);
    metadataTextbox.drawFastHLine(20, 18, 200, TFT_WHITE);

    metadataTextbox.setTextColor(TFT_WHITE, TFT_BLACK);
    metadataTextbox.setTextSize(2);

    //title
    metadataTextbox.setCursor(40 - titleScrollX, 2);
    metadataTextbox.print(songTitle);
    //artist
    metadataTextbox.setCursor(50 - artistScrollX, 20);
    metadataTextbox.print(artistName);

    // title scrolling
    if (titleWidth > 75) {
     titleScrollX++;

     if (titleScrollX > titleWidth + 40) {
       titleScrollX = -40;
      }
    }

    // artist scrolling
    if (artistWidth > 75) {

  if (millis() % 2 == 0) {   // only scroll every other frame
    artistScrollX++;
  }

  if (artistScrollX > artistWidth + 40) {
    artistScrollX = -240;
  }
}

    // draw sprite at bottom of screen
    metadataTextbox.pushSprite(0, 185);
  }
}

void drawSpectrum(){
  //fps limited to 60
  static unsigned long lastFrame = 0;
  if(millis() - lastFrame < 16) return;
  lastFrame = millis();

    int barWidth = 18;
    int spacing = 6;
    int startX = 24;
    int bottomY = 150;

    for(int i=0;i<NUM_BANDS;i++){

        int x = startX + i*(barWidth+spacing);

        // smooth decay
        if(spectrumBars[i] >= displayedBars[i]) {
          displayedBars[i] = spectrumBars[i];
        } 
        else {
          displayedBars[i] *= 0.92;   // smooth decay
        } 

        int oldHeight = prevBars[i];
        int newHeight = displayedBars[i];

        // erase only the part that shrank
        if(newHeight < oldHeight){
            tft.fillRect(
                x,
                bottomY-oldHeight,
                barWidth,
                oldHeight-newHeight,
                TFT_BLACK
            );
        }

        // draw only the new part that grew
        if(newHeight > oldHeight){
            tft.fillRect(
                x,
                bottomY-newHeight,
                barWidth,
                newHeight-oldHeight,
                TFT_GREEN
            );
        }

        prevBars[i] = newHeight;
    }
}
//animation to play for 3 secs after a song starts
void drawSongPopup(){

    // limit animation to ~60 FPS
    static unsigned long lastFrame = 0;
    if(millis() - lastFrame < 16) return;
    lastFrame = millis();

    popupSprite.fillSprite(TFT_BLACK);

    int cx = 120;
    int cy = 60;
    int radius = 55;

    // spinning lines
    for(int i=0;i<16;i++){

        float angle = spinAngle + i*22.5;

        float a1 = angle * DEG_TO_RAD;
        float a2 = (angle+10) * DEG_TO_RAD;

        int x1 = cx + cos(a1)*radius;
        int y1 = cy + sin(a1)*radius;

        int x2 = cx + cos(a2)*radius;
        int y2 = cy + sin(a2)*radius;

        popupSprite.drawLine(x1,y1,x2,y2,TFT_SKYBLUE);
    }

    spinAngle += 1.5;

    popupSprite.setTextSize(2);
    popupSprite.setTextColor(TFT_WHITE, TFT_BLACK);
    popupSprite.setTextDatum(MC_DATUM);

    int titleX = 120;
    int artistX = 120;

    // TITLE SCROLL
    if(popupTitleWidth > 200){

        titleX = 120 - popupScrollX;

        popupScrollX++;

        if(popupScrollX > popupTitleWidth + 120){
            popupScrollX = -120;
        }
    }

    // ARTIST SCROLL
    if(popupArtistWidth > 200){

        artistX = 120 - popupArtistScrollX;

        if(millis() % 2 == 0){
            popupArtistScrollX++;
        }

        if(popupArtistScrollX > popupArtistWidth + 120){
            popupArtistScrollX = -120;
        }
    }

    popupSprite.drawString(songTitle, titleX, 50);
    popupSprite.drawString(artistName, artistX, 80);

    popupSprite.pushSprite(0,60);
}

