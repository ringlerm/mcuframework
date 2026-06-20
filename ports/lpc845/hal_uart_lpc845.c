/**
 * @file    hal_uart_lpc845.c
 * @brief   HAL UART port implementation for NXP LPC845 (Cortex-M0+).
 *
 * @details Implements the @ref hal_uart.h interface for only 3 of the five USART
 *          peripherals available on the LPC845.
 *
 *          ### Hardware resources used
 *
 *          | Instance     | Base address  | SYSAHBCLKCTRL bit | PRESETCTRL bit | NVIC IRQ |
 *          |--------------|---------------|-------------------|----------------|----------|
 *          | HAL_UART_ID_0 (USART0) | 0x40064000 | 14 | 3 | 3 |
 *          | HAL_UART_ID_1 (USART1) | 0x40068000 | 15 | 4 | 4 |
 *          | HAL_UART_ID_2 (USART2) | 0x4006C000 | 16 | 5 | 5 |
 *
 *          ### Clock architecture (UM11029 §13, §18)
 *
 *
 *          ### Switch matrix note
 *
 *          This file does NOT configure the switch matrix (SWM) or IOCON.
 *          Pin assignment must be done by the application before calling
 *          @ref hal_uart_init, because pin selection is board-specific and
 *          outside the scope of a peripheral driver.
 *
 * @note    This file must only be compiled when TARGET_LPC845 is defined.
 *          A compile-time guard at the top enforces this.
 *
 * @note    Includes only @c "../../target.h".  Never includes LPC845.h
 *          directly.  The device header is pulled in transitively through
 *          target.h as required by the project porting rules.
 *
 * @author  mcuframework contributors
 * @version 1.0.0
 */

/*===========================================================================*
 * Target guard — compile-time enforcement
 *===========================================================================*/

#include "../../target.h"

#ifndef TARGET_LPC845
#error "Este archivo solo debe compilarse con TARGET_LPC845 definido en target.h"
#endif

/*===========================================================================*
 * Includes
 *===========================================================================*/

#include "../../hal/hal_uart.h"
#include "../../lib/circular_queue/circular_queue.h"
#include <stddef.h>
#include <string.h>     /* memset */

/*===========================================================================*
 * Private constants
 *===========================================================================*/

/*===========================================================================*
 * Private constants — SYSCON bit definitions
 * -------------------------------------------------------------------------
 * UM11029 Rev 1.7, Chapter 8 (SYSCON).
 *===========================================================================*/

/** @brief Maximum number of UART instances available on the LPC845. */
#define HAL_UART_LPC845_INSTANCE_COUNT  (3u)

/** @brief Oversampling ratio (16× — OSR register value = ratio - 1). */
#define HAL_UART_OSR_VALUE              (15u)   /* 16× oversampling */

/** @brief UARTCLKDIV: divide main clock by 1 before the FRG. */
#define HAL_UART_UARTCLKDIV             (1u)

/**
 * @brief   SYSAHBCLKCTRL bit positions for each USART peripheral.
 *
 * @details UM11029 Table 54 — SYSAHBCLKCTRL bit description:
 *          Bit 14: UART0, Bit 15: UART1, Bit 16: UART2,
 *          Bit 17: UART3, Bit 18: UART4.
 */
static const uint8_t s_clk_bit[HAL_UART_LPC845_INSTANCE_COUNT] =
{
    SYSCON_SYSAHBCLKCTRL0_UART0_SHIFT,    /* USART0 */
    SYSCON_SYSAHBCLKCTRL0_UART1_SHIFT,    /* USART1 */
    SYSCON_SYSAHBCLKCTRL0_UART2_SHIFT,    /* USART2 */
};

/**
 * @brief   PRESETCTRL bit positions for each USART peripheral.
 *
 * @details UM11029 Table 148 — PRESETCTRL bit description:
 *          Bit 3: UART0, Bit 4: UART1, Bit 5: UART2,
 *          Bit 6: UART3, Bit 7: UART4.
 */
static const uint8_t s_rst_bit[HAL_UART_LPC845_INSTANCE_COUNT] =
{
    SYSCON_PRESETCTRL0_UART0_RST_N_SHIFT,     /* USART0 */
    SYSCON_PRESETCTRL0_UART1_RST_N_SHIFT,     /* USART1 */
    SYSCON_PRESETCTRL0_UART2_RST_N_SHIFT,     /* USART2 */
};

/**
 * @brief   NVIC IRQ numbers for each USART peripheral.
 *
 * @details UM11029 Table 108 — NVIC interrupt connections:
 *          UART0_IRQ = 3, UART1_IRQ = 4, UART2_IRQ = 5,
 *          UART3_IRQ = 6, UART4_IRQ = 7.
 */
static const IRQn_Type s_irq[HAL_UART_LPC845_INSTANCE_COUNT] =
{
    USART0_IRQn,    /* HAL_UART_ID_0 */
    USART1_IRQn,    /* HAL_UART_ID_1 */
    USART2_IRQn,    /* HAL_UART_ID_2 */
};



/*===========================================================================*
 * Private types
 *===========================================================================*/

/**
 * @brief   Internal descriptor for one UART instance.
 *
 * @details Holds the queue control blocks and backing buffers for TX and RX,
 *          a pointer to the hardware peripheral registers, and a flag
 *          indicating whether the instance has been initialised.
 */
typedef struct
{
    USART_Type *    p_regs;         /**< Pointer to hardware register block.  */
    cqueue_t        tx_queue;       /**< TX circular queue control block.     */
    cqueue_t        rx_queue;       /**< RX circular queue control block.     */
    uint8_t         tx_buf[HAL_UART_TX_QUEUE_SIZE]; /**< TX backing store.   */
    uint8_t         rx_buf[HAL_UART_RX_QUEUE_SIZE]; /**< RX backing store.   */
    bool            initialised;    /**< True after successful hal_uart_init. */
} hal_uart_instance_t;

/*===========================================================================*
 * Private storage — static pool of instances
 *===========================================================================*/

/**
 * @brief   Static pool of UART descriptors — one per physical peripheral.
 *
 * @details Zero-initialised at program startup.  Each instance is activated
 *          by @ref hal_uart_init.
 */
static hal_uart_instance_t s_instances[HAL_UART_LPC845_INSTANCE_COUNT];

/**
 * @brief   Register base addresses for each USART peripheral.
 *
 * @details Taken from the LPC845 memory map (UM11029 §2.2):
 *          USART0 = 0x40064000, USART1 = 0x40068000, ...
 *          The CMSIS header defines LPC_USART0 through LPC_USART4 which
 *          resolve to the same values.
 */
static USART_Type * const s_regs[HAL_UART_LPC845_INSTANCE_COUNT] =
{
    USART0,     /* HAL_UART_ID_0 — base 0x40064000 */
    USART1,     /* HAL_UART_ID_1 — base 0x40068000 */
    USART2,     /* HAL_UART_ID_2 — base 0x4006C000 */
};

/*===========================================================================*
 * Private helpers
 *===========================================================================*/

/**
 * @brief   Validate a uart_id and return true if it is in range.
 *
 * @param[in]   uart_id     ID to validate.
 * @return  @c true if valid, @c false otherwise.
 */
static bool is_valid_id(hal_uart_id_t uart_id)
{
    return ((uint32_t)uart_id < (uint32_t)HAL_UART_LPC845_INSTANCE_COUNT);
}
/*===========================================================================*
 * implementacion propia
 *===========================================================================*/




/**
 * @brief   Build the CFG register value for a given frame configuration.
 *
 * @param[in]   p_config    Desired frame configuration.  NULL → 8N1.
 * @return  32-bit CFG value (without ENABLE bit).
 */
static uint32_t build_cfg(const hal_uart_config_t * p_config)
{
    uint32_t cfg = 0u;

    /* Data bits */
    if (p_config == NULL)
    {
        cfg |= USART_CFG_DATALEN(1u);
    }
    else
    {
        switch (p_config->data_bits)
        {
            case HAL_UART_DATABITS_7:
                cfg |= USART_CFG_DATALEN(0u);
                break;
            case HAL_UART_DATABITS_9:
                cfg |= USART_CFG_DATALEN(2u);
                break;
            case HAL_UART_DATABITS_8: /* fall-through */
            default:
                cfg |= USART_CFG_DATALEN(1u);
                break;
        }

        /* Parity */
        switch (p_config->parity)
        {
            case HAL_UART_PARITY_EVEN:
                cfg |= USART_CFG_PARITYSEL(0b10);
                break;
            case HAL_UART_PARITY_ODD:
                cfg |= USART_CFG_PARITYSEL(0b11);
                break;
            case HAL_UART_PARITY_NONE: /* fall-through */
            default:
                cfg |= USART_CFG_PARITYSEL(0b00);
                break;
        }

        /* Stop bits */
        if (p_config->stop_bits == HAL_UART_STOPBITS_2)
        {
            cfg |= USART_CFG_STOPLEN(1u);
        }
        else
        {
            cfg |= USART_CFG_STOPLEN(0u);
        }
    }

    return cfg;
}

/**
 * @brief   Common ISR body — called from each USARTx_IRQHandler.
 *
 * @details Handles both RX (RXRDY) and TX (TXRDY) in a single function to
 *          avoid code duplication across the five ISRs.
 *
 *          RX path: reads RXDAT and pushes into rx_queue.
 *          TX path: pops from tx_queue and writes to TXDAT; if queue empties,
 *                   disables the TXRDY interrupt via INTENCLR.
 *
 * @param[in]   idx     Index into s_instances[] (0..4).
 */
static void uart_isr_common(uint32_t idx)
{
    hal_uart_instance_t * const p_inst = &s_instances[idx];
    USART_Type * const          p_regs = p_inst->p_regs;
    uint8_t                     byte;

    /* --- RX path --------------------------------------------------------- */
    if ((p_regs->STAT & USART_STAT_RXRDY_MASK) != 0u)
    {
        /*
         * Read RXDAT to clear the RXRDY flag.
         * Bits [8:0] hold the received data; bit8 is valid only for 9-bit
         * frames.  Masking to uint8_t is correct for 7/8-bit frames.
         *
         * If the RX queue is full, the incoming byte is discarded.  This
         * prevents the queue from blocking the ISR; a future version may
         * add an overrun flag.
         */
        byte = (uint8_t)(p_regs->RXDAT & 0xFFu);
        (void)cqueue_push(&p_inst->rx_queue, &byte);
    }

    /* --- TX path --------------------------------------------------------- */
    if ((p_regs->STAT & USART_STAT_TXRDY_MASK) != 0u)
    {
        /*
         * Check whether TXRDY interrupt is actually enabled before acting.
         * INTSTAT reflects enabled interrupts only, so reading it avoids
         * a spurious pop when the TXRDY flag fires but the interrupt was
         * already disabled by flush_tx.
         *
         * UM11029 §18.6.7 — INTSTAT: mirrors INTENSET masked with STAT.
         */
        if ((p_regs->INTENSET & USART_INTENSET_TXIDLEEN_MASK) != 0u)
        {
            if (cqueue_pop(&p_inst->tx_queue, &byte) == CQUEUE_OK)
            {
                /* Write byte to transmit data register. */
                p_regs->TXDAT = (uint32_t)byte;
            }
            else
            {
                /*
                 * Queue is empty — disable TXRDY interrupt.
                 * Writing 1 to INTENCLR bit 2 clears the TXRDYEN bit in
                 * INTENSET without affecting any other interrupt enables.
                 * UM11029 §18.6.4 — INTENCLR.
                 */
                p_regs->INTENCLR = USART_INTENCLR_TXRDYCLR(1);
            }
        }
    }
}

/*===========================================================================*
 * ISR definitions — one per USART peripheral
 *===========================================================================*/

/**
 * @brief   USART0 interrupt service routine.
 * @note    IRQ number 3 (UM11029 Table 108).
 */
void USART0_IRQHandler(void)
{
    uart_isr_common(0u);
}

/**
 * @brief   USART1 interrupt service routine.
 * @note    IRQ number 4.
 */
void USART1_IRQHandler(void)
{
    uart_isr_common(1u);
}

/**
 * @brief   USART2 interrupt service routine.
 * @note    IRQ number 5.
 */
void USART2_IRQHandler(void)
{
    uart_isr_common(2u);
}

/**
 * @brief   USART3 interrupt service routine.
 * @note    IRQ number 6.
 */
void USART3_IRQHandler(void)
{
    uart_isr_common(3u);
}

/**
 * @brief   USART4 interrupt service routine.
 * @note    IRQ number 7.
 */
void USART4_IRQHandler(void)
{
    uart_isr_common(4u);
}

/*===========================================================================*
 * Public API — implementation
 *===========================================================================*/

/**
 * @brief Configura el pin físico para la señal de transmisión (TX) de una UART.
 */
hal_uart_status_t hal_uart_setpin_tx(hal_uart_id_t uart_id, hal_gpio_pin_t pin_tx)
{
    /* Calcula el índice global del pin linealizando el puerto y el pin (Puerto * 32 + Pin) */
    uint32_t idx_pin = pin_tx.pin + (pin_tx.port * 32);
    
    /* Validación de límites del pin físico dentro del rango de la Switch Matrix (SWM) */
    if(idx_pin > 53u) /* SWM soporta los números de pin 0..53 (P0_0..P0_31, P1_0..P1_21) */
    {
        return HAL_UART_ERR;
    }
    
    /* Validación de la existencia del ID de la UART solicitada */
    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }
    
    /* --- Habilitación de Periférico SWM --- */
    /* Habilita el reloj (Clock) para el bloque SWM en el System Control */
    SYSCON->SYSAHBCLKCTRL0 |= (1u << SYSCON_SYSAHBCLKCTRL0_SWM_SHIFT);
    /* Aplica un reset de hardware al bloque SWM (asertar reset) */
    SYSCON->PRESETCTRL0 &= ~(1u << SYSCON_PRESETCTRL0_SWM_RST_N_SHIFT);
    /* Libera el reset del bloque SWM para permitir su operación (deasertar reset) */
    SYSCON->PRESETCTRL0 |=  (1u << SYSCON_PRESETCTRL0_SWM_RST_N_SHIFT);
    
    /* --- Asignación del Pin en la Switch Matrix --- */
    switch (uart_id)
    {
        case HAL_UART_ID_0:
            /* Limpia la configuración previa de USART0_TXD en PINASSIGN0 */
            SWM0->PINASSIGN.PINASSIGN0 &= ~SWM_PINASSIGN0_U0_TXD_O_MASK;
            /* Asigna el nuevo pin mapeado a la señal USART0_TXD */
            SWM0->PINASSIGN.PINASSIGN0 |= SWM_PINASSIGN0_U0_TXD_O(idx_pin);
            return HAL_UART_OK;
            break;

        case HAL_UART_ID_1:
            /* Limpia la configuración previa de USART1_TXD en PINASSIGN1 */
            SWM0->PINASSIGN.PINASSIGN1 &= ~SWM_PINASSIGN1_U1_TXD_O_MASK;
            /* Asigna el nuevo pin mapeado a la señal USART1_TXD */
            SWM0->PINASSIGN.PINASSIGN1 |= SWM_PINASSIGN1_U1_TXD_O(idx_pin);
            return HAL_UART_OK;
            break;

        case HAL_UART_ID_2:
            /* Limpia la configuración previa de USART2_TXD en PINASSIGN2 */
            SWM0->PINASSIGN.PINASSIGN2 &= ~SWM_PINASSIGN2_U2_TXD_O_MASK;
            /* Asigna el nuevo pin mapeado a la señal USART2_TXD */
            SWM0->PINASSIGN.PINASSIGN2 |= SWM_PINASSIGN2_U2_TXD_O(idx_pin);
            return HAL_UART_OK;
            break;

        default:
            return HAL_UART_ERR_INVALID_ID;
            break;
    }

    return HAL_UART_ERR; /* Retorno de seguridad por ID de UART o Pin inválido. */
}

/**
 * @brief Configura el pin físico para la señal de recepción (RX) de una UART.
 */
hal_uart_status_t hal_uart_setpin_rx(hal_uart_id_t uart_id, hal_gpio_pin_t pin_rx)
{
    /* Calcula el índice global del pin linealizando el puerto y el pin (Puerto * 32 + Pin) */
    uint32_t idx_pin = pin_rx.pin + (pin_rx.port * 32);
    
    /* Validación de límites del pin físico dentro del rango de la Switch Matrix (SWM) */
    if(idx_pin > 53u) /* SWM soporta los números de pin 0..53 (P0_0..P0_31, P1_0..P1_21) */
    {
        return HAL_UART_ERR;
    }
    
    /* Validación de la existencia del ID de la UART solicitada */
    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }
    
    /* --- Habilitación de Periférico SWM --- */
    /* Habilita el reloj (Clock) para el bloque SWM en el System Control */
    SYSCON->SYSAHBCLKCTRL0 |= (1u << SYSCON_SYSAHBCLKCTRL0_SWM_SHIFT);
    /* Aplica un reset de hardware al bloque SWM (asertar reset) */
    SYSCON->PRESETCTRL0 &= ~(1u << SYSCON_PRESETCTRL0_SWM_RST_N_SHIFT);
    /* Libera el reset del bloque SWM para permitir su operación (deasertar reset) */
    SYSCON->PRESETCTRL0 |=  (1u << SYSCON_PRESETCTRL0_SWM_RST_N_SHIFT);
    
    /* --- Asignación del Pin en la Switch Matrix --- */
    switch (uart_id)
    {
        case HAL_UART_ID_0:
            /* Limpia la configuración previa de USART0_RXD en PINASSIGN0 */
            SWM0->PINASSIGN.PINASSIGN0 &= ~SWM_PINASSIGN0_U0_RXD_I_MASK;
            /* Asigna el nuevo pin mapeado a la señal USART0_RXD */
            SWM0->PINASSIGN.PINASSIGN0 |= SWM_PINASSIGN0_U0_RXD_I(idx_pin);
            return HAL_UART_OK;
            break;

        case HAL_UART_ID_1:
            /* Limpia la configuración previa de USART1_RXD en PINASSIGN1 */
            SWM0->PINASSIGN.PINASSIGN1 &= ~SWM_PINASSIGN1_U1_RXD_I_MASK;
            /* Asigna el nuevo pin mapeado a la señal USART1_RXD */
            SWM0->PINASSIGN.PINASSIGN1 |= SWM_PINASSIGN1_U1_RXD_I(idx_pin);
            return HAL_UART_OK;
            break;

        case HAL_UART_ID_2:
            /* Limpia la configuración previa de USART2_RXD en PINASSIGN2 */
            SWM0->PINASSIGN.PINASSIGN2 &= ~SWM_PINASSIGN2_U2_RXD_I_MASK;
            /* Asigna el nuevo pin mapeado a la señal USART2_RXD */
            SWM0->PINASSIGN.PINASSIGN2 |= SWM_PINASSIGN2_U2_RXD_I(idx_pin);
            return HAL_UART_OK;
            break;

        default:
            return HAL_UART_ERR_INVALID_ID;
            break;
    }

    return HAL_UART_ERR; /* Retorno de seguridad por ID de UART o Pin inválido. */
}

/**
 * @brief Configura el pin físico para la señal de control de flujo Request to Send (RTS) de una UART.
 */
hal_uart_status_t hal_uart_setpin_rts(hal_uart_id_t uart_id, hal_gpio_pin_t pin_rts)
{
    /* Calcula el índice global del pin linealizando el puerto y el pin (Puerto * 32 + Pin) */
    uint32_t idx_pin = pin_rts.pin + (pin_rts.port * 32);
    
    /* Validación de límites del pin físico dentro del rango de la Switch Matrix (SWM) */
    if(idx_pin > 53u) /* SWM soporta los números de pin 0..53 (P0_0..P0_31, P1_0..P1_21) */
    {
        return HAL_UART_ERR;
    }
    
    /* Validación de la existencia del ID de la UART solicitada */
    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }
    
    /* --- Habilitación de Periférico SWM --- */
    /* Habilita el reloj (Clock) para el bloque SWM en el System Control */
    SYSCON->SYSAHBCLKCTRL0 |= (1u << SYSCON_SYSAHBCLKCTRL0_SWM_SHIFT);
    /* Aplica un reset de hardware al bloque SWM (asertar reset) */
    SYSCON->PRESETCTRL0 &= ~(1u << SYSCON_PRESETCTRL0_SWM_RST_N_SHIFT);
    /* Libera el reset del bloque SWM para permitir su operación (deasertar reset) */
    SYSCON->PRESETCTRL0 |=  (1u << SYSCON_PRESETCTRL0_SWM_RST_N_SHIFT);
    
    /* --- Asignación del Pin en la Switch Matrix --- */
    switch (uart_id)
    {
        case HAL_UART_ID_0:
            /* Limpia la configuración previa de USART0_RTS en PINASSIGN0 */
            SWM0->PINASSIGN.PINASSIGN0 &= ~SWM_PINASSIGN0_U0_RTS_O_MASK;
            /* Asigna el nuevo pin mapeado a la señal USART0_RTS */
            SWM0->PINASSIGN.PINASSIGN0 |= SWM_PINASSIGN0_U0_RTS_O(idx_pin);
            return HAL_UART_OK;
            break;

        case HAL_UART_ID_1:
            /* Limpia la configuración previa de USART1_RTS en PINASSIGN1 */
            SWM0->PINASSIGN.PINASSIGN1 &= ~SWM_PINASSIGN1_U1_RTS_O_MASK;
            /* Asigna el nuevo pin mapeado a la señal USART1_RTS */
            SWM0->PINASSIGN.PINASSIGN1 |= SWM_PINASSIGN1_U1_RTS_O(idx_pin);
            return HAL_UART_OK;
            break;

        case HAL_UART_ID_2:
            /* Nota: La señal RTS de la UART2 se ubica en el registro PINASSIGN3 */
            /* Limpia la configuración previa de USART2_RTS en PINASSIGN3 */
            SWM0->PINASSIGN.PINASSIGN3 &= ~SWM_PINASSIGN3_U2_RTS_O_MASK;
            /* Asigna el nuevo pin mapeado a la señal USART2_RTS */
            SWM0->PINASSIGN.PINASSIGN3 |= SWM_PINASSIGN3_U2_RTS_O(idx_pin);
            return HAL_UART_OK;
            break;

        default:
            return HAL_UART_ERR_INVALID_ID;
            break;
    }

    return HAL_UART_ERR; /* Retorno de seguridad por ID de UART o Pin inválido. */
}

/**
 * @brief Configura el pin físico para la señal de control de flujo Clear to Send (CTS) de una UART.
 */
hal_uart_status_t hal_uart_setpin_cts(hal_uart_id_t uart_id, hal_gpio_pin_t pin_cts)
{
    /* Calcula el índice global del pin linealizando el puerto y el pin (Puerto * 32 + Pin) */
    uint32_t idx_pin = pin_cts.pin + (pin_cts.port * 32);
    
    /* Validación de límites del pin físico dentro del rango de la Switch Matrix (SWM) */
    if(idx_pin > 53u) /* SWM soporta los números de pin 0..53 (P0_0..P0_31, P1_0..P1_21) */
    {
        return HAL_UART_ERR;
    }
    
    /* Validación de la existencia del ID de la UART solicitada */
    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }
    
    /* --- Habilitación de Periférico SWM --- */
    /* Habilita el reloj (Clock) para el bloque SWM en el System Control */
    SYSCON->SYSAHBCLKCTRL0 |= (1u << SYSCON_SYSAHBCLKCTRL0_SWM_SHIFT);
    /* Aplica un reset de hardware al bloque SWM (asertar reset) */
    SYSCON->PRESETCTRL0 &= ~(1u << SYSCON_PRESETCTRL0_SWM_RST_N_SHIFT);
    /* Libera el reset del bloque SWM para permitir su operación (deasertar reset) */
    SYSCON->PRESETCTRL0 |=  (1u << SYSCON_PRESETCTRL0_SWM_RST_N_SHIFT);
    
    /* --- Asignación del Pin en la Switch Matrix --- */
    switch (uart_id)
    {
        case HAL_UART_ID_0:
            /* Limpia la configuración previa de USART0_CTS en PINASSIGN0 */
            SWM0->PINASSIGN.PINASSIGN0 &= ~SWM_PINASSIGN0_U0_CTS_I_MASK;
            /* Asigna el nuevo pin mapeado a la señal USART0_CTS */
            SWM0->PINASSIGN.PINASSIGN0 |= SWM_PINASSIGN0_U0_CTS_I(idx_pin);
            return HAL_UART_OK;
            break;

        case HAL_UART_ID_1:
            /* Nota: La señal CTS de la UART1 se ubica en el registro PINASSIGN2 */
            /* Limpia la configuración previa de USART1_CTS en PINASSIGN2 */
            SWM0->PINASSIGN.PINASSIGN2 &= ~SWM_PINASSIGN2_U1_CTS_I_MASK;
            /* Asigna el nuevo pin mapeado a la señal USART1_CTS */
            SWM0->PINASSIGN.PINASSIGN2 |= SWM_PINASSIGN2_U1_CTS_I(idx_pin);
            return HAL_UART_OK;
            break;

        case HAL_UART_ID_2:
            /* Nota: La señal CTS de la UART2 se ubica en el registro PINASSIGN3 */
            /* Limpia la configuración previa de USART2_CTS en PINASSIGN3 */
            SWM0->PINASSIGN.PINASSIGN3 &= ~SWM_PINASSIGN3_U2_CTS_I_MASK;
            /* Asigna el nuevo pin mapeado a la señal USART2_CTS */
            SWM0->PINASSIGN.PINASSIGN3 |= SWM_PINASSIGN3_U2_CTS_I(idx_pin);
            return HAL_UART_OK;
            break;

        default:
            return HAL_UART_ERR_INVALID_ID;
            break;
    }

    return HAL_UART_ERR; /* Retorno de seguridad por ID de UART o Pin inválido. */
}


//REVISADO
hal_uart_status_t hal_uart_init(hal_uart_id_t uart_id, uint32_t baud_rate)
{
    hal_uart_instance_t *   p_inst;
    USART_Type *            p_regs;
    uint32_t                idx;
    hal_uart_status_t       status;
    uint32_t                d;

    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }

    idx    = (uint32_t)uart_id;
    p_inst = &s_instances[idx];
    p_regs = s_regs[idx];

    NVIC_DisableIRQ(s_irq[idx]);

    p_regs->INTENCLR = 0xFFFFFFFFu;   /* Disable all USART interrupts. */
    p_regs->CFG      = 0u;  /* Disable USART (clear ENABLE bit) and reset other settings to default. */

    /*
     * Step 3 — Enable the USART peripheral clock via SYSAHBCLKCTRL.
     *          UM11029 Table 54.
     */
    SYSCON->SYSAHBCLKCTRL0 |= (1u << s_clk_bit[idx]);

    /*
     * Step 4 — Assert then deassert reset for the USART peripheral.
     *          UM11029 Table 50 — PRESETCTRL: 0 = reset asserted,
     *                                         1 = reset de-asserted.
     *          Sequence: clear bit (assert reset) → set bit (release reset).
     */
    SYSCON->PRESETCTRL0 &= ~(1u << s_rst_bit[idx]);
    SYSCON->PRESETCTRL0 |=  (1u << s_rst_bit[idx]);


    /*
     * Step 6 — Set OSR (oversampling) and BRG (baud rate generator).
     *
     *          OSR register: bits [3:0] = oversampling ratio - 1.
     *          Default reset value is 0xF (16×), which is what we use.
     *          UM11029 §18.6.9 — OSR.
     *
     *          BRG register: bits [15:0] = divisor - 1.
     *          UM11029 §18.6.8 — BRG.
     *
     *          d = MainClock / (baud_rate * (OSR+1)) — recomputed locally
     *          because configure_baud() does not return it.
     */
    p_regs->OSR = HAL_UART_OSR_VALUE;

    //baud rate = FCLK/((OSRVAL+1) x (BRGVAL+1)).
    //BRGVAL = FCLK/((OSRVAL + 1) x baud rate) – 1
    //(assumes FCLK  oversample rate x baud rate)

    d = (CLK_HZ / HAL_UART_UARTCLKDIV)
        / (baud_rate * (HAL_UART_OSR_VALUE + 1u));

    if (d == 0u)
    {
        d = 1u;     /* Minimum divisor: d=1 → BRG=0. */
    }

    p_regs->BRG = (uint32_t)(d - 1u);

    /*
     * Step 7 — Configure frame format: 8N1 (default).
     *          Build CFG without ENABLE bit; set ENABLE separately after
     *          queues are ready to avoid missing an early RX byte.
     */
    p_regs->CFG = build_cfg(NULL);  /* 8N1, ENABLE=0 */

    /*
     * Step 8 — Initialise (or re-initialise) TX and RX queues.
     */
    p_inst->p_regs = p_regs;

    (void)cqueue_init(&p_inst->tx_queue,
                      p_inst->tx_buf,
                      sizeof(uint8_t),
                      (uint16_t)HAL_UART_TX_QUEUE_SIZE);

    (void)cqueue_init(&p_inst->rx_queue,
                      p_inst->rx_buf,
                      sizeof(uint8_t),
                      (uint16_t)HAL_UART_RX_QUEUE_SIZE);

    /*
     * Step 9 — Enable the peripheral (set ENABLE bit in CFG).
     *          Once ENABLE = 1, the USART begins sampling the RX pin.
     *          UM11029 §18.6.1 — CFG bit 0.
     */
    p_regs->CFG |= USART_CFG_ENABLE(1);

    /*
     * Step 10 — Enable RXRDY interrupt and set initialised flag.
     *           TXRDY interrupt is left disabled until bytes are pushed.
     */
    p_regs->INTENSET = USART_INTENSET_RXRDYEN(1);

    p_inst->initialised = true;

    /*
     * Step 11 — Configure and enable NVIC.
     *           Priority 3 (lower than SysTick at 0, giving room for
     *           time-critical ISRs).  Application may override.
     *           Cortex-M0+ supports 4 priority levels (bits [7:6] only).
     */
    NVIC_SetPriority(s_irq[idx], 3u);
    NVIC_EnableIRQ(s_irq[idx]);

    return HAL_UART_OK;
}

/* -------------------------------------------------------------------------- */
//REVISADO
hal_uart_status_t hal_uart_set_config(hal_uart_id_t           uart_id,
                                       const hal_uart_config_t * p_config)
{
    hal_uart_instance_t *   p_inst;
    USART_Type *            p_regs;
    uint32_t                idx;
    uint32_t                cfg;

    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }

    idx    = (uint32_t)uart_id;
    p_inst = &s_instances[idx];

    if (!p_inst->initialised)
    {
        return HAL_UART_ERR_NOT_INIT;
    }

    if (p_config == NULL)
    {
        return HAL_UART_ERR_NULL_PTR;
    }

    p_regs = p_inst->p_regs;

    /*
     * To change frame format, the peripheral must be disabled (ENABLE = 0).
     * UM11029 §18.6.1: registers other than STAT, INTENSET, INTENCLR, TXDAT
     * must not be written while ENABLE = 1.
     *
     * Sequence:
     *   1. Wait for TX to be idle (shift register empty).
     *   2. Disable NVIC to prevent re-entrant ISR during reconfiguration.
     *   3. Clear ENABLE.
     *   4. Write new CFG (without ENABLE).
     *   5. Re-enable peripheral.
     *   6. Re-enable NVIC.
     */

    /* Wait for TX idle (TXIDLE bit in STAT). */
    while ((p_regs->STAT & USART_STAT_TXIDLE_MASK) == 0u)
    {
        /* spin */
    }

    NVIC_DisableIRQ(s_irq[idx]);

    /* Preserve ENABLE=0, rewrite CFG with new format. */
    cfg = build_cfg(p_config);
    p_regs->CFG = cfg;              /* ENABLE=0, new format bits. */
    p_regs->CFG = cfg | USART_CFG_ENABLE(1);  /* ENABLE=1, new format bits. */

    NVIC_EnableIRQ(s_irq[idx]);

    return HAL_UART_OK;
}

/* -------------------------------------------------------------------------- */
//REVISADO
hal_uart_status_t hal_uart_write_byte(hal_uart_id_t uart_id, uint8_t byte)
{
    hal_uart_instance_t *   p_inst;
    cqueue_status_t         q_status;
    uint32_t                idx;

    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }

    idx    = (uint32_t)uart_id;
    p_inst = &s_instances[idx];

    if (!p_inst->initialised)
    {
        return HAL_UART_ERR_NOT_INIT;
    }

    /*
     * Push byte into TX queue.
     * cqueue_push is protected by CQUEUE_ENTER_CRITICAL / EXIT_CRITICAL
     * internally, so it is safe to call from main-loop context while the
     * TXRDY ISR may also be accessing the queue.
     */
    q_status = cqueue_push(&p_inst->tx_queue, &byte);

    if (q_status == CQUEUE_FULL)
    {
        return HAL_UART_ERR_TX_FULL;
    }

    /*
     * Enable TXRDY interrupt so the ISR can drain the queue.
     * Writing 1 to INTENSET bit 2 is idempotent if already enabled.
     * UM11029 §18.6.3 — INTENSET.
     */
    p_inst->p_regs->INTENSET = USART_INTENSET_TXRDYEN(1);

    return HAL_UART_OK;
}

/* -------------------------------------------------------------------------- */
//REVISADO
hal_uart_status_t hal_uart_write_buf(hal_uart_id_t    uart_id,
                                     const uint8_t * p_data,
                                     uint16_t         length)
{
    hal_uart_instance_t * p_inst;
    uint32_t                idx;
    uint16_t                i;

    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }

    idx    = (uint32_t)uart_id;
    p_inst = &s_instances[idx];

    if (!p_inst->initialised)
    {
        return HAL_UART_ERR_NOT_INIT;
    }

    if (p_data == NULL)
    {
        return HAL_UART_ERR_NULL_PTR;
    }

    if (length == 0u)
    {
        return HAL_UART_OK;
    }

    /* * Comprobación "Todo o Nada" usando los miembros del struct cqueue_t.
     * Espacio disponible = Capacidad Máxima - Elementos Actuales
     */
    if (length > (p_inst->tx_queue.capacity - p_inst->tx_queue.count))
    {
        return HAL_UART_ERR_TX_FULL;
    }

    /* En este punto está garantizado que hay espacio para todo el bloque */
    for (i = 0u; i < length; i++)
    {
        (void)cqueue_push(&p_inst->tx_queue, &p_data[i]);
    }

    /* Activamos la interrupción de transmisión ya que hay datos en la cola */
    p_inst->p_regs->INTENSET = USART_INTENSET_TXRDYEN(1);

    return HAL_UART_OK;
}
/* -------------------------------------------------------------------------- */
//REVISADO
hal_uart_status_t hal_uart_read_byte(hal_uart_id_t uart_id, uint8_t * p_byte)
{
    hal_uart_instance_t *   p_inst;
    uint32_t                idx;
    cqueue_status_t         q_status;

    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }

    idx    = (uint32_t)uart_id;
    p_inst = &s_instances[idx];

    if (!p_inst->initialised)
    {
        return HAL_UART_ERR_NOT_INIT;
    }

    if (p_byte == NULL)
    {
        return HAL_UART_ERR_NULL_PTR;
    }

    q_status = cqueue_pop(&p_inst->rx_queue, p_byte);

    if (q_status == CQUEUE_EMPTY)
    {
        return HAL_UART_ERR_RX_EMPTY;
    }

    return HAL_UART_OK;
}

/* -------------------------------------------------------------------------- */

//REVISADO
hal_uart_status_t hal_uart_read_buf(hal_uart_id_t   uart_id,
                                     uint8_t * p_buf,
                                     uint16_t        length)
{
    hal_uart_instance_t * p_inst;
    uint32_t                idx;
    uint16_t                i;

    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }

    idx    = (uint32_t)uart_id;
    p_inst = &s_instances[idx];

    if (!p_inst->initialised)
    {
        return HAL_UART_ERR_NOT_INIT;
    }

    if (p_buf == NULL)
    {
        return HAL_UART_ERR_NULL_PTR;
    }

    if (length == 0u)
    {
        return HAL_UART_OK;
    }

    /* * Comprobación "Todo o Nada" usando la función oficial de la API.
     * Si la cantidad de elementos disponibles es menor a la requerida, abortamos.
     */
    if (cqueue_count(&p_inst->rx_queue) < length)
    {
        return HAL_UART_ERR_RX_EMPTY;
    }

    /* En este punto está garantizado que hay suficientes bytes en la cola */
    for (i = 0u; i < length; i++)
    {
        (void)cqueue_pop(&p_inst->rx_queue, &p_buf[i]);
    }

    return HAL_UART_OK;
}

/* -------------------------------------------------------------------------- */
//REVISADO
uint16_t hal_uart_rx_available(hal_uart_id_t uart_id)
{
    uint32_t idx;

    if (!is_valid_id(uart_id))
    {
        return 0u;
    }

    idx = (uint32_t)uart_id;

    if (!s_instances[idx].initialised)
    {
        return 0u;
    }

    return cqueue_count(&s_instances[idx].rx_queue);
}

/* -------------------------------------------------------------------------- */
//REVISADO
uint16_t hal_uart_tx_free(hal_uart_id_t uart_id)
{
    uint32_t    idx;
    uint16_t    count;

    if (!is_valid_id(uart_id))
    {
        return 0u;
    }

    idx = (uint32_t)uart_id;

    if (!s_instances[idx].initialised)
    {
        return 0u;
    }

    count = cqueue_count(&s_instances[idx].tx_queue);

    return (uint16_t)(HAL_UART_TX_QUEUE_SIZE - (uint32_t)count);
}

/* -------------------------------------------------------------------------- */
//REVISADO
hal_uart_status_t hal_uart_flush_rx(hal_uart_id_t uart_id)
{
    uint32_t idx;

    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }

    idx = (uint32_t)uart_id;

    if (!s_instances[idx].initialised)
    {
        return HAL_UART_ERR_NOT_INIT;
    }

    (void)cqueue_flush(&s_instances[idx].rx_queue);

    return HAL_UART_OK;
}

/* -------------------------------------------------------------------------- */
//REVISADO
hal_uart_status_t hal_uart_flush_tx(hal_uart_id_t uart_id)
{
    uint32_t    idx;
    USART_Type * p_regs;

    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }

    idx = (uint32_t)uart_id;

    if (!s_instances[idx].initialised)
    {
        return HAL_UART_ERR_NOT_INIT;
    }

    p_regs = s_instances[idx].p_regs;

    /*
     * Disable TXRDY interrupt before flushing the queue to avoid a race
     * condition where the ISR pops a byte from the queue simultaneously
     * with cqueue_flush resetting it.
     *
     * Sequence:
     *   1. Disable TXRDY interrupt (INTENCLR bit 2).
     *   2. Flush TX queue.
     *
     * Note: any byte already in the hardware shift register will still be
     * transmitted completely.  This is by design and documented in
     * hal_uart.h.
     */
    p_regs->INTENCLR = USART_INTENCLR_TXRDYCLR(1);

    (void)cqueue_flush(&s_instances[idx].tx_queue);

    return HAL_UART_OK;
}
