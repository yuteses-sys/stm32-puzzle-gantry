#ifndef GANTRY_APP_H
#define GANTRY_APP_H

typedef enum
{
  GANTRY_APP_OK = 0U,
  GANTRY_APP_ERROR_AXIS_INIT,
  GANTRY_APP_ERROR_UART_INIT
} GantryAppResult_t;

GantryAppResult_t GantryApp_Init(void);
void GantryApp_Process(void);

#endif /* GANTRY_APP_H */
