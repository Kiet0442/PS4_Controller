#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "DS4Controller.h"

extern "C" void app_main(void) {
    DS4.begin();
    while (true) {
        DS4.update();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
