#include <stdint.h>

volatile uint16_t dummy_temp = 0;

int main(void) {
    for (;;) {
        dummy_temp++;
    }
}
