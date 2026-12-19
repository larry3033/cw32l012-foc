/**
 * @file cw32l012_gpio.c
 * @author WHXY
 * @brief
 * @version 0.1
 * @date 2024-08-07
 *
 * @copyright Copyright (c) 2022
 *
 */
/*******************************************************************************
*
* 代码许可和免责信息
* 武汉芯源半导体有限公司授予您使用所有编程代码示例的非专属的版权许可，您可以由此
* 生成根据您的特定需要而定制的相似功能。根据不能被排除的任何法定保证，武汉芯源半
* 导体有限公司及其程序开发商和供应商对程序或技术支持（如果有）不提供任何明示或暗
* 含的保证或条件，包括但不限于暗含的有关适销性、适用于某种特定用途和非侵权的保证
* 或条件。
* 无论何种情形，武汉芯源半导体有限公司及其程序开发商或供应商均不对下列各项负责，
* 即使被告知其发生的可能性时，也是如此：数据的丢失或损坏；直接的、特别的、附带的
* 或间接的损害，或任何后果性经济损害；或利润、业务、收入、商誉或预期可节省金额的
* 损失。
* 某些司法辖区不允许对直接的、附带的或后果性的损害有任何的排除或限制，因此某些或
* 全部上述排除或限制可能并不适用于您。
*
*******************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "cw32l012_gpio.h"
#include "cw32l012_sysctrl.h"
//=============================================================================
//参数校验宏（仅供库内部使用）
#define IS_GPIO_ALL_PERIPH(PERIPH) (((PERIPH) == CW_GPIOA) || \
                                     ((PERIPH) == CW_GPIOB) || \
                                     ((PERIPH) == CW_GPIOC) || \
                                     ((PERIPH) == CW_GPIOF))

#define IS_GPIO_PIN(PIN)            (((PIN) & 0xFFFFu) != 0x0000u)

#define IS_GPIO_MODE(MODE)          (((MODE) == GPIO_MODE_ANALOG)       || \
                                     ((MODE) == GPIO_MODE_INPUT)        || \
                                     ((MODE) == GPIO_MODE_INPUT_PULLUP) || \
                                     ((MODE) == GPIO_MODE_OUTPUT_PP)    || \
                                     ((MODE) == GPIO_MODE_OUTPUT_OD))

#define IS_GPIO_IT(IT)              (((IT) == GPIO_IT_NONE)             || \
                                     ((IT) == GPIO_IT_RISING)           || \
                                     ((IT) == GPIO_IT_FALLING)          || \
                                     ((IT) == GPIO_IT_RISING_FALLING))

#define IS_GPIO_AF(AF)              (((AF) <= 9))

//=============================================================================
//GPIO 初始化，多个引脚
/**
 * @brief GPIO 初始化，可同时设置多个引脚或单个引脚
 *
 * @param GPIOx 参数为下列参数之一：
 *        @arg CW_GPIOA CW_GPIOB CW_GPIOC CW_GPIOF
 * @param GPIO_InitStruct 参见GPIO_InitTypeDef的定义
 * @note  输出模式下，建议先调用 GPIO_WritePin 设置初始电平，再调用本函数切换方向，
 *        以避免方向切换瞬间产生电平毛刺。
 */
void GPIO_Init(GPIO_TypeDef  *GPIOx, GPIO_InitTypeDef *GPIO_InitStruct)
{
    assert_param(IS_GPIO_ALL_PERIPH(GPIOx));
    assert_param(IS_GPIO_PIN(GPIO_InitStruct->Pins));
    assert_param(IS_GPIO_MODE(GPIO_InitStruct->Mode));
    assert_param(IS_GPIO_IT(GPIO_InitStruct->IT));

    switch ((uint32_t)GPIOx)
    {
        case (uint32_t)CW_GPIOA:
            CW_SYSCTRL->AHBEN |= SYSCTRL_KEY | SYSCTRL_AHBEN_GPIOA_Msk;
            break;

        case (uint32_t)CW_GPIOB:
            CW_SYSCTRL->AHBEN |= SYSCTRL_KEY | SYSCTRL_AHBEN_GPIOB_Msk;
            break;
        case (uint32_t)CW_GPIOC:
            CW_SYSCTRL->AHBEN |= SYSCTRL_KEY | SYSCTRL_AHBEN_GPIOC_Msk;
            break;
        case (uint32_t)CW_GPIOF:
            CW_SYSCTRL->AHBEN |= SYSCTRL_KEY | SYSCTRL_AHBEN_GPIOF_Msk;
            break;            
        default:
            break;
    }

    if (GPIO_InitStruct->Mode == GPIO_MODE_ANALOG)      //模拟功能
    {
        REGBITS_SET(GPIOx->ANALOG, GPIO_InitStruct->Pins);
    }
    else
    {
        REGBITS_CLR(GPIOx->ANALOG, GPIO_InitStruct->Pins);                  //数字功能

        if ((GPIO_InitStruct->Mode & GPIO_MODE_INPUT) == GPIO_MODE_INPUT)  //输入模式
        {
            REGBITS_SET(GPIOx->DIR, GPIO_InitStruct->Pins);
            
            REGBITS_CLR(GPIOx->PUR, GPIO_InitStruct->Pins);

            if (GPIO_InitStruct->Mode == GPIO_MODE_INPUT_PULLUP)
            {
                REGBITS_SET(GPIOx->PUR, GPIO_InitStruct->Pins);               
            }           

            REGBITS_CLR(GPIOx->RISEIE, GPIO_InitStruct->Pins);
            REGBITS_CLR(GPIOx->FALLIE, GPIO_InitStruct->Pins);

            if ((GPIO_InitStruct->IT & GPIO_IT_RISING) == GPIO_IT_RISING)
            {
                REGBITS_SET(GPIOx->RISEIE, GPIO_InitStruct->Pins);
            }

            if ((GPIO_InitStruct->IT & GPIO_IT_FALLING) == GPIO_IT_FALLING)
            {
                REGBITS_SET(GPIOx->FALLIE, GPIO_InitStruct->Pins);
            }

            /* 清除目标引脚的中断挂起标志，防止使能NVIC后触发伪中断 */
            if (GPIO_InitStruct->IT != GPIO_IT_NONE)
            {
                GPIOx->ICR = ~((uint32_t)GPIO_InitStruct->Pins);
            }
        }
        else                                                           //输出模式
        {
            REGBITS_CLR(GPIOx->DIR, GPIO_InitStruct->Pins);

            if (GPIO_InitStruct->Mode == GPIO_MODE_OUTPUT_PP)
            {
                REGBITS_CLR(GPIOx->OPENDRAIN, GPIO_InitStruct->Pins);
            }
            else
            {
                REGBITS_SET(GPIOx->OPENDRAIN, GPIO_InitStruct->Pins);
            }
        }        
    }
}

//=============================================================================
//GPIO 反初始化， 多个引脚
/**
 * @brief GPIO 去初始化，可同时设置多个引脚或单个引脚
 *
 * @param GPIOx 参数为下列参数之一：
 *        @arg CW_GPIOA CW_GPIOB CW_GPIOC CW_GPIOF
 *
 * @param GPIO_Pins 参数取值如下
 *        @arg GPIO_PIN_0/1/2.../15/ALL 可通过与运算同时操作多个引脚
 */
void GPIO_DeInit(GPIO_TypeDef  *GPIOx, uint32_t GPIO_Pins)
{
    assert_param(IS_GPIO_ALL_PERIPH(GPIOx));

    switch ((uint32_t)GPIOx)
    {
        case (uint32_t)CW_GPIOA:
            CW_SYSCTRL->AHBEN |= SYSCTRL_KEY | SYSCTRL_AHBEN_GPIOA_Msk;
            break;
        case (uint32_t)CW_GPIOB:
            CW_SYSCTRL->AHBEN |= SYSCTRL_KEY | SYSCTRL_AHBEN_GPIOB_Msk;
            break;
        case (uint32_t)CW_GPIOC:
            CW_SYSCTRL->AHBEN |= SYSCTRL_KEY | SYSCTRL_AHBEN_GPIOC_Msk;
            break;
        case (uint32_t)CW_GPIOF:
            CW_SYSCTRL->AHBEN |= SYSCTRL_KEY | SYSCTRL_AHBEN_GPIOF_Msk;
            break;
        default:
            return;
    }

    REGBITS_SET(GPIOx->ANALOG, GPIO_Pins);
    REGBITS_SET(GPIOx->DIR, GPIO_Pins);
    REGBITS_CLR(GPIOx->PUR, GPIO_Pins);
//    REGBITS_CLR(GPIOx->PDR, GPIO_Pins);
    REGBITS_CLR(GPIOx->RISEIE, GPIO_Pins);
    REGBITS_CLR(GPIOx->FALLIE, GPIO_Pins);
    REGBITS_CLR(GPIOx->OPENDRAIN, GPIO_Pins);
}
//=============================================================================
//获取指定引脚电平，一个引脚
//注意：建议采用宏函数来获取引脚电平，例PA00_GETVALUE()
/**
 * @brief 获取一个引脚的电平
 *
 * @param GPIOx 参数为下列参数之一：
 *        @arg CW_GPIOA CW_GPIOB CW_GPIOC CW_GPIOF
 * @param GPIO_Pin 参数取值如下
 *        @arg GPIO_PIN_0/1/2.../15
 * @return GPIO_PinState 取值如下:
 *        @arg GPIO_Pin_SET
 *        @arg GPIO_Pin_RESET
 */
GPIO_PinState GPIO_ReadPin(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin)
{
    assert_param(IS_GPIO_ALL_PERIPH(GPIOx));
    assert_param(IS_GPIO_PIN(GPIO_Pin));

    if (GPIOx->IDR & GPIO_Pin)
    {
        return (GPIO_Pin_SET);
    }

    return (GPIO_Pin_RESET);
}

//=============================================================================
//设置指定引脚电平，多个引脚
//注意：如只操作一只引脚，建议采用宏函数，例PA00_SETHIGH(), PA00_SETLOW()
/**
 * @brief 设置指定引脚电平，可同时设置多个引脚
 *
 * @param GPIOx GPIOx 参数为下列参数之一：
 *        @arg CW_GPIOA CW_GPIOB CW_GPIOC CW_GPIOF
 * @param GPIO_Pins 参数取值如下
 *        @arg GPIO_PIN_0/1/2.../15/ALL;
 * @param PinState 取值如下:
 *        @arg GPIO_Pin_SET
 *        @arg GPIO_Pin_RESET
 */
void GPIO_WritePin(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pins, GPIO_PinState PinState)
{
    assert_param(IS_GPIO_ALL_PERIPH(GPIOx));
    assert_param(IS_GPIO_PIN(GPIO_Pins));

    if (PinState == GPIO_Pin_SET)
    {
        GPIOx->BSRR = GPIO_Pins;
    }
    else
    {
        GPIOx->BRR = GPIO_Pins;
    }
}

/**
 * @brief 设置指定引脚端口的输出值
 *
 * @param GPIOx GPIOx 参数为下列参数之一：
 *        @arg CW_GPIOA CW_GPIOB CW_GPIOC CW_GPIOF
 * @param Value 端口输出值，直接写入 ODR 寄存器，影响全部 16 个引脚
 */
void GPIO_Write(GPIO_TypeDef* GPIOx, uint16_t Value)
{
    assert_param(IS_GPIO_ALL_PERIPH(GPIOx));

    GPIOx->ODR = Value;

}


//=============================================================================
//翻转指定引脚电平，多个引脚
//注意：如只操作一只引脚，建议采用宏函数，例PA00_TOG()
/**
 * @brief 翻转指定引脚电平，可同时设置多个引脚
 *
 * @param GPIOx 参数为下列参数之一：
 *        @arg CW_GPIOA CW_GPIOB CW_GPIOC CW_GPIOF
 * @param GPIO_Pins 要翻转的引脚掩码，可同时操作多个引脚
 */
void GPIO_TogglePin(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pins)
{
    assert_param(IS_GPIO_ALL_PERIPH(GPIOx));
    assert_param(IS_GPIO_PIN(GPIO_Pins));

    GPIOx->TOG = GPIO_Pins;
}


//=============================================================================
//将PA13/PA14设置成GPIO
/**
 * @brief 将PA13/PA14设置成GPIO（关闭SWD功能）
 *
 * @note  调用后 PA13/PA14 可作为普通 GPIO 使用，但将失去 SWD 调试能力。
 *        恢复 SWD 功能须调用 GPIO_GPIO2SWD。
 */
void GPIO_SWD2GPIO(void)
{
    CW_SYSCTRL->CR2 = (CW_SYSCTRL->CR2 & ~(SYSCTRL_KEY_MASK | SYSCTRL_CR2_SWDIO_Msk))
                       | SYSCTRL_KEY | SYSCTRL_SWDIODIS;
}

/**
 * @brief 将PA13/PA14设置成SWD，PA13/SWDIO PA14/SWCLK
 *
 */
void GPIO_GPIO2SWD(void)
{
    CW_SYSCTRL->CR2 = (CW_SYSCTRL->CR2 & ~(SYSCTRL_KEY_MASK | SYSCTRL_CR2_SWDIO_Msk))
                       | SYSCTRL_KEY | SYSCTRL_SWDIOEN;
}

//=============================================================================
//配置端口滤波
// FltClk 只能是宏定义中定义的参数
/**
 * @brief 配置端口滤波
 *
 * @param GPIOx 参数为下列参数之一：
 *        @arg CW_GPIOA CW_GPIOB CW_GPIOC CW_GPIOF
 * @param GPIO_Pins 要使能滤波的引脚掩码，可同时配置多个引脚
 * @param FltClk 只能是宏定义中定义的参数 GPIO_FLTCLK_xxx
 * @note  同一端口共用一个 FLTCLK 时钟源，修改 FLTCLK 会影响该端口所有已使能滤波的引脚。
 *        本函数仅使能指定引脚的滤波，不会关闭同一端口其他引脚的滤波使能。
 */
void GPIO_ConfigFilter(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pins, uint32_t FltClk)
{
    assert_param(IS_GPIO_ALL_PERIPH(GPIOx));
    assert_param(IS_GPIO_PIN(GPIO_Pins));

    /* 读-改-写：保留其他引脚的滤波使能位，仅修改目标引脚和FLTCLK */
    uint32_t tmp = GPIOx->FILTER & ~((uint32_t)GPIO_Pins);
    tmp = (tmp & ~(0x7UL << 16)) | FltClk | GPIO_Pins;
    GPIOx->FILTER = tmp;
}

//=============================================================================
//配置端口辅助功能
/**
 * @brief 配置端口复用功能
 *
 * @param GPIOx 参数为下列参数之一：
 *        @arg CW_GPIOA CW_GPIOB CW_GPIOC CW_GPIOF
 * @param GPIO_Pin GPIO_PIN_x，可同时设置多个引脚
 * @param GPIO_AFx 复用功能编号，取值范围 0~9
 * @note  调用本函数前须先通过 GPIO_Init 将引脚配置为数字输入或数字输出模式，
 *        并使能对应端口时钟。
 */
void GPIO_SetAlternateFunction(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, uint16_t GPIO_AFx)
{
    assert_param(IS_GPIO_ALL_PERIPH(GPIOx));
    assert_param(IS_GPIO_PIN(GPIO_Pin));
    assert_param(IS_GPIO_AF(GPIO_AFx));

    uint8_t i;

    for (i = 0; i < 16; i++)
    {
        if (GPIO_Pin & (1U << i))
        {
            if (i < 8)
            {
                GPIOx->AFRL = (GPIOx->AFRL & (~(0xFUL << (i * 4)))) | ((uint32_t)(GPIO_AFx & 0xF) << (i * 4));
            }
            else
            {
                GPIOx->AFRH = (GPIOx->AFRH & (~(0xFUL << ((i - 8) * 4)))) | ((uint32_t)(GPIO_AFx & 0xF) << ((i - 8) * 4));
            }
        }
    }
}

