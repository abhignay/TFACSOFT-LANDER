#include <Adafruit_NeoPixel.h>

// defining led and buzzer
#define PIN 2
Adafruit_NeoPixel led = Adafruit_NeoPixel(1, PIN);

int buzzer = 15; // buzzer pin is 15 
unsigned long lastPeriodStart; // just defining the variables for the buzzer to beep without delay
const int onDuration = 500;
const int periodDuration = 1000;

// start led and buzzer
void beginStateIndication(){
    pinMode(buzzer, OUTPUT);
    led.setBrightness(250);
    led.begin();
    led.show();

}

// led blinking sequences
void led_init(){  
    int blink = (millis() % 1000) < 900; // 1000 is the period between blinks, 500 is the length of blink
    led.setPixelColor( 0, blink * 255, blink * 70, blink * 12); // white
    led.show();

    if (millis()- lastPeriodStart >= periodDuration){
        lastPeriodStart = millis();
        tone(buzzer, 1567, onDuration); // play 2451 Hz tone in background for 'onDuration'
    }
}

void led_idle()
{
    int blink = (millis() % 1000) < 900; // 1000 is the period between blinks, 500 is the length of blink
    led.setPixelColor( 0, blink * 0, blink * 255, blink * 0); // green
    led.show();
  
    if (millis()- lastPeriodStart >= periodDuration){
        lastPeriodStart = millis();
        tone(buzzer, 2451, onDuration); // play 2451 Hz tone in background for 'onDuration'
    }
}

void led_motorStartup(){
    int blink = (millis() % 1000) < 900; // 1000 is the period between blinks, 500 is the length of blink
    led.setPixelColor( 0, blink * 0, blink * 100, blink * 50); // white
    led.show();
    
    if (millis()- lastPeriodStart >= periodDuration){
        lastPeriodStart = millis();
        tone(buzzer, 2100, onDuration); // play 2451 Hz tone in background for 'onDuration'
    }
}

void led_takeoff(){
    int blink = (millis() % 1000) < 900; // 1000 is the period between blinks, 500 is the length of blink
    led.setPixelColor( 0, blink * 255, blink * 255, blink * 255); // white
    led.show();
    
    if (millis()- lastPeriodStart >= periodDuration){
        lastPeriodStart = millis();
        tone(buzzer, 1750, onDuration); // play 2451 Hz tone in background for 'onDuration'
    }
}

void led_hover(){
    int blink = (millis() % 1000) < 900; // 1000 is the period between blinks, 500 is the length of blink
    led.setPixelColor( 0, blink * 0, blink * 100, blink * 100); // cyan blue
    led.show();
    
    if (millis()- lastPeriodStart >= periodDuration){
        lastPeriodStart = millis();
        tone(buzzer, 570, onDuration); // play 2451 Hz tone in background for 'onDuration'
    }
}

void led_hoverEnd(){
    int blink = (millis() % 1000) < 900; // 1000 is the period between blinks, 500 is the length of blink
    led.setPixelColor( 0, blink * 200, blink * 80, blink * 30); // cyan blue
    led.show();
    
    if (millis()- lastPeriodStart >= periodDuration){
        lastPeriodStart = millis();
        tone(buzzer, 800, onDuration); // play 2451 Hz tone in background for 'onDuration'
    }
}

void led_descent(){
    int blink = (millis() % 1000) < 900; // 1000 is the period between blinks, 500 is the length of blink
    led.setPixelColor( 0, blink * 0, blink * 0, blink * 255); // blue
    led.show();
    
    if (millis()- lastPeriodStart >= periodDuration){
        lastPeriodStart = millis();
        tone(buzzer, 1234, onDuration); // play 2451 Hz tone in background for 'onDuration'
    }
}

void led_abort(){
    int blink = (millis() % 1000) < 900; // 1000 is the period between blinks, 500 is the length of blink
    led.setPixelColor( 0, blink * 255, blink * 0, blink * 0); // red
    led.show();
    
    if (millis()- lastPeriodStart >= periodDuration){
        lastPeriodStart = millis();
        tone(buzzer, 1466, onDuration); // play 2451 Hz tone in background for 'onDuration'
    }
}

void led_under200m(){
    int blink = (millis() % 1000) < 900; // 1000 is the period between blinks, 500 is the length of blink
    led.setPixelColor( 0, blink * 255, blink * 165, blink * 0); // orange
    led.show();
    
    if (millis()- lastPeriodStart >= periodDuration){
        lastPeriodStart = millis();
        tone(buzzer, 969, onDuration); // play 2451 Hz tone in background for 'onDuration'
    }
}

void led_landed(){
    int blink = (millis() % 1000) < 900; // 1000 is the period between blinks, 500 is the length of blink
    led.setPixelColor( 0, blink * 255, blink * 255, blink * 0); // yellow
    led.show();
    
    if (millis()- lastPeriodStart >= periodDuration){
        lastPeriodStart = millis();
        tone(buzzer, 357, onDuration); // play 2451 Hz tone in background for 'onDuration'
    }
}

void led_party(){
    int blink = (millis() % 1000) < 900; // 1000 is the period between blinks, 500 is the length of blink
    led.setPixelColor( 0, blink * 252, blink * 15, blink * 192); // hot pink
    
    led.show();
    
    if (millis()- lastPeriodStart >= periodDuration){
        lastPeriodStart = millis();
        tone(buzzer, 2345, onDuration); // play 2451 Hz tone in background for 'onDuration'
    }
}