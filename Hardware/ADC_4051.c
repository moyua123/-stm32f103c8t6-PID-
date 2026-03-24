#include "ADC_4051.h"

/* ---------- 硬件定义 ---------- */
#define S0_PIN GPIO_Pin_12
#define S1_PIN GPIO_Pin_14
#define S2_PIN GPIO_Pin_15

#define ADC_PORT GPIOA
#define ADC_PIN  GPIO_Pin_4
#define ADC_CH   ADC_Channel_4

/* ---------- 内部函数 ---------- */
static void HC4051_Select(uint8_t ch)
{
    GPIO_WriteBit(GPIOA, S0_PIN, (ch & 0x01) ? Bit_SET : Bit_RESET);
	GPIO_WriteBit(GPIOC, S1_PIN, (ch & 0x02) ? Bit_SET : Bit_RESET);
	GPIO_WriteBit(GPIOC, S2_PIN, (ch & 0x04) ? Bit_SET : Bit_RESET);

}

static uint16_t ADC_ReadOnce(void)
{
    ADC_RegularChannelConfig(ADC1, ADC_CH, 1, ADC_SampleTime_55Cycles5);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
    while (!ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC));
    return ADC_GetConversionValue(ADC1);
}

/* ---------- 对外接口 ---------- */
void HC4051_ADC_Init(void)
{
    RCC_APB2PeriphClockCmd(
        RCC_APB2Periph_GPIOA |
        RCC_APB2Periph_GPIOC |
        RCC_APB2Periph_ADC1,
        ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;

    // ========== 通道选择 S0~S2：推挽输出 ==========
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    /* PA12 → S0 */
    GPIO_InitStructure.GPIO_Pin = S0_PIN;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PC14、PC15 → S1、S2 */
    GPIO_InitStructure.GPIO_Pin = S1_PIN | S2_PIN;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    // ========== ADC 输入 PA4：模拟输入 ==========
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_InitStructure.GPIO_Pin = ADC_PIN;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    ADC_InitTypeDef ADC_InitStructure;
    ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;
    ADC_InitStructure.ADC_ScanConvMode = DISABLE;
    ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
    ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;
    ADC_InitStructure.ADC_NbrOfChannel = 1;
    ADC_Init(ADC1, &ADC_InitStructure);

    ADC_Cmd(ADC1, ENABLE);

    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1));
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1));
}

uint16_t HC4051_ReadChannel(uint8_t ch)
{
    HC4051_Select(ch);
    for (volatile int i = 0; i < 50; i++);  // 通道稳定
    return ADC_ReadOnce();
}

void HC4051_ReadAll(uint16_t *buf)
{
    for (uint8_t i = 0; i < 8; i++)
    {
        buf[i] = HC4051_ReadChannel(i);
    }
}
