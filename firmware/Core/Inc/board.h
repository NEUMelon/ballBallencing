#ifndef BOARD_H
#define BOARD_H

void Board_InitClock(void);
void Board_InitPins(void);
void Board_InitUart(void);
void Board_WaitStartup(void);
void UART_SendText(const char *text);

#endif
