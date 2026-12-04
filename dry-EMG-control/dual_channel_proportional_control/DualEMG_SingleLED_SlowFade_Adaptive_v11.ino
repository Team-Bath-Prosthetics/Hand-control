// Arduino Nano ESP32: A0/A1 = two analogue EMG modules; D3 = ONE PWM LED.
// A successful six-second REST + six-second CLOSE calibration is mandatory.
// LED fade is timer-based; Schmitt ON/OFF thresholds govern activation.
// Keep EMG_Controller.h next to this file in the same Arduino sketch folder.
#include "EMG_Controller.h"
