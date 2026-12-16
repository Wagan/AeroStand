/* Заглушка USB-заголовка для хостовых тестов cmd_parser.c. */
#ifndef STUB_USBD_CDC_IF_H
#define STUB_USBD_CDC_IF_H
#include <stdint.h>
#define USBD_OK                 0
#define USBD_STATE_CONFIGURED   0x03U
typedef struct { uint8_t dev_state; } USBD_HandleTypeDef;
uint8_t CDC_Transmit_HS(uint8_t *Buf, uint16_t Len);
#endif
