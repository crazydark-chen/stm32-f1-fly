#ifndef _NRF24L01_H
#define _NRF24L01_H

#include "main.h"
#include "spi.h"
#include <stdio.h>

#define MY_RF_CH 40//选择射频信道
#define RX_MODE 0
#define TX_MODE 1

#define NRF24L01_CSN_LOW HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port, SPI1_NSS_Pin, GPIO_PIN_RESET)
#define NRF24L01_CSN_HIGH HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port, SPI1_NSS_Pin, GPIO_PIN_SET)
#define NRF24L01_CE_LOW HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET)  // 假设CE引脚为PA4
#define NRF24L01_CE_HIGH HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET)   // 假设CE引脚为PA4
#define READ_NRF24L01_IRQ HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3)                 // 假设IRQ引脚为PA3

// NRF24L01 引脚定义
#define MOSI P13 // 主出从入引脚 (输出)
#define MISO P10 // 主入从出引脚 (输入)
#define SCK P12  // 串行时钟引脚 (输出)
#define CSN P15  // 从机选择引脚 (输出到CSN)
#define CE P14   // 芯片使能引脚信号 (输出)
#define IRQ P11  // 中断信号，来自nRF24L01 (输入)

#define TX_ADR_WIDTH 5    // 5字节宽度的发送/接收地址
#define TX_PLOAD_WIDTH 28 // 数据通道有效数据宽度

//********************************************************************************************************************//
// SPI(NRF24L01) 命令
#define NRF24L01_READ_REG 0x00  // 定义读取寄存器命令
#define NRF24L01_WRITE_REG 0x20 // 定义写入寄存器命令
#define RD_RX_PLOAD 0x61      // 定义RX有效载荷寄存器地址
#define WR_TX_PLOAD 0xA0      // 定义TX有效载荷寄存器地址
#define FLUSH_TX 0xE1         // 定义清空TX寄存器命令
#define FLUSH_RX 0xE2         // 定义清空RX寄存器命令
#define REUSE_TX_PL 0xE3      // 定义重用TX有效载荷寄存器命令
#define NOP 0xFF              // 定义空操作，可用于读取状态寄存器

//********************************************************************************************************************//
// SPI(NRF24L01) 寄存器(地址)
#define CONFIG 0x00      // '配置' 寄存器地址
#define EN_AA 0x01       // '启用自动应答' 寄存器地址
#define EN_RXADDR 0x02   // '启用的RX地址' 寄存器地址
#define SETUP_AW 0x03    // '设置地址宽度' 寄存器地址
#define SETUP_RETR 0x04  // '设置自动重传' 寄存器地址
#define RF_CH 0x05       // 'RF通道' 寄存器地址
#define RF_SETUP 0x06    // 'RF设置' 寄存器地址
#define STATUS 0x07      // '状态' 寄存器地址
#define OBSERVE_TX 0x08  // '观察TX' 寄存器地址
#define RSSI 0x09        // '接收信号强度指示器' 寄存器地址
#define RX_ADDR_P0 0x0A  // 'RX地址管道0' 寄存器地址
#define RX_ADDR_P1 0x0B  // 'RX地址管道1' 寄存器地址
#define RX_ADDR_P2 0x0C  // 'RX地址管道2' 寄存器地址
#define RX_ADDR_P3 0x0D  // 'RX地址管道3' 寄存器地址
#define RX_ADDR_P4 0x0E  // 'RX地址管道4' 寄存器地址
#define RX_ADDR_P5 0x0F  // 'RX地址管道5' 寄存器地址
#define TX_ADDR 0x10     // 'TX地址' 寄存器地址
#define RX_PW_P0 0x11    // 'RX有效载荷宽度，管道0' 寄存器地址
#define RX_PW_P1 0x12    // 'RX有效载荷宽度，管道1' 寄存器地址
#define RX_PW_P2 0x13    // 'RX有效载荷宽度，管道2' 寄存器地址
#define RX_PW_P3 0x14    // 'RX有效载荷宽度，管道3' 寄存器地址
#define RX_PW_P4 0x15    // 'RX有效载荷宽度，管道4' 寄存器地址
#define RX_PW_P5 0x16    // 'RX有效载荷宽度，管道5' 寄存器地址
#define FIFO_STATUS 0x17 // 'FIFO状态寄存器' 寄存器地址

//********************************************************************************************************************//
// 状态寄存器
#define RX_DR 0x40 // 数据就绪接收
#define TX_DS 0x20 // 数据发送完成
#define MAX_RT 0x10 // 达到最大重传次数

//********************************************************************************************************************//
// 函数声明

/**
 * @brief NRF24L01写寄存器函数
 * @param reg: 寄存器地址
 * @param data: 要写入的数据
 * @return uint8_t: 状态寄存器值
 */
uint8_t NRF24L01_Write_Reg(uint8_t reg, uint8_t data);

/**
 * @brief NRF24L01写命令函数
 * @param cmd: 命令字节
 * @param data: 要写入的数据
 * @return uint8_t: 状态寄存器值
 * @note 通过SPI发送命令字节，用于FLUSH_TX、FLUSH_RX等特殊命令
 */
uint8_t NRF24L01_Write_Cmd(uint8_t cmd, uint8_t data);

/**
 * @brief NRF24L01读寄存器函数
 * @param reg: 寄存器地址
 * @return uint8_t: 读取的寄存器值
 */
uint8_t NRF24L01_Read_Reg(uint8_t reg);

/**
 * @brief NRF24L01写多个字节到缓冲区
 * @param reg: 寄存器地址
 * @param pBuf: 数据缓冲区指针
 * @param len: 数据长度
 */
void NRF24L01_Write_Buf(uint8_t reg, uint8_t *pBuf, uint8_t len);

/**
 * @brief NRF24L01从缓冲区读取多个字节
 * @param reg: 寄存器地址
 * @param pBuf: 数据缓冲区指针
 * @param len: 数据长度
 */
void NRF24L01_Read_Buf(uint8_t reg, uint8_t *pBuf, uint8_t len);

/**
 * @brief NRF24L01初始化函数
 * @return uint8_t: 初始化状态，0-成功，1-失败
 */
uint8_t NRF24L01_Init(void);

/**
 * @brief NRF24L01发送模式设置
 */
void NRF24L01_TX_Mode(void);

/**
 * @brief NRF24L01接收模式设置
 */
void NRF24L01_RX_Mode(void);

/**
 * @brief NRF24L01发送数据
 * @param tx_buf: 发送数据缓冲区
 * @return uint8_t: 发送状态，0-发送成功，1-发送失败
 */
uint8_t NRF24L01_TxPacket(uint8_t *tx_buf);

/**
 * @brief NRF24L01接收数据
 * @param rx_buf: 接收数据缓冲区
 * @return uint8_t: 接收状态，0-接收到数据，1-未接收到数据
 */
uint8_t NRF24L01_RxPacket(uint8_t *rx_buf);

/**
 * @brief NRF24L01检查本地通信状态
 * @return uint8_t: 通信状态，0-通信正常，1-通信异常
 */
uint8_t NRF24L01_Check(void);

/**
 * @brief NRF24L01获取状态
 * @return uint8_t: 状态寄存器值
 */
uint8_t NRF24L01_GetStatus(void);

/**
 * @brief NRF24L01清空FIFO
 */
void NRF24L01_ClearFIFO(void);

/**
 * @brief NRF24L01设置RF通道
 * @param channel: RF通道号 (0-125)
 */
void NRF24L01_SetChannel(uint8_t channel);

/**
 * @brief NRF24L01设置发射功率
 * @param power: 发射功率 (0-3)
 */
void NRF24L01_SetPower(uint8_t power);

/**
 * @brief NRF24L01设置数据传输率
 * @param data_rate: 数据传输率 (0-2)
 */
void NRF24L01_SetDataRate(uint8_t data_rate);

extern uint16_t connect_flag;
extern uint8_t rx_buff[TX_PLOAD_WIDTH];
extern uint8_t tx_buff[TX_PLOAD_WIDTH];
#endif
