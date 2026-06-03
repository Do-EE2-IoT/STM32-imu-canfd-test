#include "debug_log.h"

#include <stdio.h>

#define DEBUG_LOG_BUFFER_SIZE 160U

static void DebugLog_Write(const char *data, uint16_t len);
static void DebugLog_WriteChar(char ch);

void DebugLog_Init(uint32_t baudrate)
{
  uint32_t pclk;

  __HAL_RCC_USART1_CLK_ENABLE();

  CLEAR_BIT(USART1->CR1, USART_CR1_UE);
  USART1->CR1 = 0U;
  USART1->CR2 = 0U;
  USART1->CR3 = 0U;

#if defined(USART_PRESC_PRESCALER)
  USART1->PRESC = 0U;
#endif

  pclk = HAL_RCC_GetPCLK2Freq();
  USART1->BRR = (pclk + (baudrate / 2U)) / baudrate;
  SET_BIT(USART1->CR1, USART_CR1_TE | USART_CR1_RE);
  SET_BIT(USART1->CR1, USART_CR1_UE);
}

void log_printf(const char *fmt, ...)
{
  char buffer[DEBUG_LOG_BUFFER_SIZE];
  va_list args;
  int len;

  va_start(args, fmt);
  len = vsnprintf(buffer, sizeof(buffer), fmt, args);
  va_end(args);

  if (len <= 0)
  {
    return;
  }

  if ((uint32_t)len >= sizeof(buffer))
  {
    len = (int)sizeof(buffer) - 1;
  }

  DebugLog_Write(buffer, (uint16_t)len);
}

static void DebugLog_Write(const char *data, uint16_t len)
{
  uint16_t i;

  for (i = 0U; i < len; i++)
  {
    DebugLog_WriteChar(data[i]);
  }
}

static void DebugLog_WriteChar(char ch)
{
  if (ch == '\n')
  {
    DebugLog_WriteChar('\r');
  }

#if defined(USART_ISR_TXE_TXFNF)
  while ((USART1->ISR & USART_ISR_TXE_TXFNF) == 0U)
#else
  while ((USART1->ISR & USART_ISR_TXE) == 0U)
#endif
  {
  }

  USART1->TDR = (uint8_t)ch;
}
