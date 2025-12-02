#include "NRF2401.h"

uint16_t connect_flag=1;//连接状态标志位，用于后续判断是否失联
uint8_t rx_buff[TX_PLOAD_WIDTH]={0};//定义接收遥控数据的数组
uint8_t tx_buff[TX_PLOAD_WIDTH]={0};
/**
 * @brief NRF24L01写寄存器函数
 * @param reg: 寄存器地址
 * @param data: 要写入的数据
 * @return uint8_t: 状态寄存器值
 * @note 通过SPI向指定寄存器写入数据
 */
uint8_t NRF24L01_Write_Reg(uint8_t reg, uint8_t data)
{
    uint8_t status = 0;
    /* 1、片选选中 */
    NRF24L01_CSN_LOW;
    /* 2、写入寄存器地址并获取状态 */
    status = Driver_SPI_SwapByte(NRF24L01_WRITE_REG + reg);
    /* 3、写入数据 */
    Driver_SPI_SwapByte(data);
    /* 4、片选取消 */
    NRF24L01_CSN_HIGH;
    return status;
}

/**
 * @brief NRF24L01写命令函数
 * @param cmd: 命令字节
 * @param data: 要写入的数据
 * @return uint8_t: 状态寄存器值
 * @note 通过SPI发送命令字节，用于FLUSH_TX、FLUSH_RX等特殊命令
 */
uint8_t NRF24L01_Write_Cmd(uint8_t cmd, uint8_t data)
{
    uint8_t status = 0;
    /* 1、片选选中 */
    NRF24L01_CSN_LOW;
    /* 2、发送命令字节并获取状态 */
    status = Driver_SPI_SwapByte(cmd);
    /* 3、写入数据 */
    Driver_SPI_SwapByte(data);
    /* 4、片选取消 */
    NRF24L01_CSN_HIGH;
    return status;
}

/**
 * @brief NRF24L01读寄存器函数
 * @param reg: 寄存器地址
 * @return uint8_t: 读取的寄存器值
 * @note 通过SPI从指定寄存器读取数据
 */
uint8_t NRF24L01_Read_Reg(uint8_t reg)
{
    uint8_t status = 0;
    /* 1、片选选中 */
    NRF24L01_CSN_LOW;
    /* 2、发送读寄存器命令 */
    Driver_SPI_SwapByte(NRF24L01_READ_REG + reg);
    /* 3、读取寄存器数据 */
    status = Driver_SPI_SwapByte(0);
    /* 4、片选取消 */
    NRF24L01_CSN_HIGH;
    return status;
}

/**
 * @brief NRF24L01写多个字节到缓冲区
 * @param reg: 寄存器地址
 * @param pBuf: 数据缓冲区指针
 * @param len: 数据长度
 * @note 通过SPI向指定寄存器写入多个字节数据
 */
void NRF24L01_Write_Buf(uint8_t reg, uint8_t *pBuf, uint8_t len)
{
    uint8_t i;
    /* 1、片选选中 */
    NRF24L01_CSN_LOW;
    /* 2、发送写寄存器命令 */
    Driver_SPI_SwapByte(NRF24L01_WRITE_REG + reg);
    /* 3、写入多个字节数据 */
    for (i = 0; i < len; i++)
    {
        Driver_SPI_SwapByte(*pBuf++);
    }
    /* 4、片选取消 */
    NRF24L01_CSN_HIGH;
}

/**
 * @brief NRF24L01从缓冲区读取多个字节
 * @param reg: 寄存器地址
 * @param pBuf: 数据缓冲区指针
 * @param len: 数据长度
 * @note 通过SPI从指定寄存器读取多个字节数据
 */
void NRF24L01_Read_Buf(uint8_t reg, uint8_t *pBuf, uint8_t len)
{
    uint8_t i;
   /* 1、片选选 中 */
    NRF24L01_CSN_LOW;
    /* 2、发送读寄存器命令 */
    Driver_SPI_SwapByte(NRF24L01_READ_REG + reg);
    /* 3、读取多个字节数据 */
    for (i = 0; i < len; i++)
    {
        pBuf[i] = Driver_SPI_SwapByte(0);
    }
    /* 4、片选取消 */
    NRF24L01_CSN_HIGH;
}

/**
 * @brief NRF24L01初始化函数
 * @return uint8_t: 初始化状态，0-成功，1-失败
 * @note 配置NRF24L01的基本参数和模式
 */
uint8_t NRF24L01_Init(void)
{
    uint8_t status;
    
    /* 1、复位芯片 */
    NRF24L01_CE_LOW;
    NRF24L01_CSN_HIGH;
    
    /* 2、延时等待芯片稳定 */
    HAL_Delay(5);
    
    /* 3、检查芯片是否正常 */
    status = NRF24L01_Read_Reg(CONFIG);
    if (status == 0xFF || status == 0x00)
    {
        return 1; // 芯片通信失败
    }
    
    /* 4、配置基本参数 */
    NRF24L01_Write_Reg(CONFIG, 0x0c);     // 上电，CRC使能，8位CRC，发送模式
    NRF24L01_Write_Reg(EN_AA, 0x01);      // 使能管道0自动应答
    NRF24L01_Write_Reg(EN_RXADDR, 0x01);  // 使能管道0接收地址
    NRF24L01_Write_Reg(SETUP_AW, 0x03);   // 5字节地址宽度
    NRF24L01_Write_Reg(SETUP_RETR, 0x1A); // 自动重传延时500us，重传15次
    NRF24L01_Write_Reg(RF_CH, MY_RF_CH);  // 设置RF通道
    NRF24L01_Write_Reg(RF_SETUP, 0x0f);   // 发射功率7dBm，数据传输率2Mbps
    
    /* 5、设置接收地址和发送地址 */
    uint8_t rx_addr[TX_ADR_WIDTH] = {0x34, 0x43, 0x10, 0x10, 0x01}; // 接收地址
    uint8_t tx_addr[TX_ADR_WIDTH] = {0x34, 0x43, 0x10, 0x10, 0x01}; // 发送地址
    
    NRF24L01_Write_Buf(RX_ADDR_P0, rx_addr, TX_ADR_WIDTH); // 设置管道0接收地址
    NRF24L01_Write_Buf(TX_ADDR, tx_addr, TX_ADR_WIDTH);    // 设置发送地址
    
    /* 6、设置有效载荷宽度 */
    NRF24L01_Write_Reg(RX_PW_P0, TX_PLOAD_WIDTH); // 管道0有效载荷宽度
    
    /* 7、清空状态寄存器 */
    NRF24L01_Write_Reg(STATUS, 0x70);
    
    /* 8、清空FIFO */
    NRF24L01_Write_Cmd(FLUSH_RX, 0x00);
    NRF24L01_Write_Cmd(FLUSH_TX, 0x00);
    
    return 0; // 初始化成功
}

/**
 * @brief NRF24L01发送模式设置
 * @note 将NRF24L01配置为发送模式
 */
void NRF24L01_TX_Mode(void)
{
    uint8_t config;
    
    /* 1、CE引脚拉低 */
    NRF24L01_CE_LOW;
    
    /* 2、配置为发送模式 */
    config = NRF24L01_Read_Reg(CONFIG);
    config &= 0xFE; // 清除PRIM_RX位，设置为发送模式
    config |= 0x02;  // PWR_UP = 1 (确保上电)
    NRF24L01_Write_Reg(CONFIG, config);
    
    /* 3、清空TX FIFO */
    NRF24L01_Write_Cmd(FLUSH_TX, 0x00);
    
    /* 4、清空状态寄存器 */
    NRF24L01_Write_Reg(STATUS, 0x70);
    
    /* 5、CE引脚拉高，开始发送 */
    NRF24L01_CE_HIGH;
}

/**
 * @brief NRF24L01接收模式设置
 * @note 将NRF24L01配置为接收模式
 */
void NRF24L01_RX_Mode(void)
{
    uint8_t config;
    
    /* 1、CE引脚拉低 */
    NRF24L01_CE_LOW;
    
    /* 2、配置为接收模式 */
    config = NRF24L01_Read_Reg(CONFIG);
    config |= 0x01; // 设置PRIM_RX位，设置为接收模式
    config |= 0x02;  // PWR_UP = 1 (确保上电)
    NRF24L01_Write_Reg(CONFIG, config);
    
    /* 3、清空RX FIFO */
    NRF24L01_Write_Cmd(FLUSH_RX, 0x00);
    
    /* 4、清空状态寄存器 */
    NRF24L01_Write_Reg(STATUS, 0x70);
    
    /* 5、CE引脚拉高，开始接收 */
    NRF24L01_CE_HIGH;
}

/**
 * @brief NRF24L01发送数据
 * @param tx_buf: 发送数据缓冲区
 * @return uint8_t: 发送状态，0-发送成功，1-发送失败
 * @note 发送指定长度的数据包
 */
uint8_t NRF24L01_TxPacket(uint8_t *tx_buf)
{
    uint8_t status=0;
    
    /* 1、设置为发送模式 */
    NRF24L01_TX_Mode();
    
    /* 2、延时等待模式切换 */
    HAL_Delay(1);
    
    /* 3、写入发送数据 */
    NRF24L01_Write_Buf(WR_TX_PLOAD, tx_buf, TX_PLOAD_WIDTH);
    
    /* 4、等待发送完成或超时 */
    uint32_t timeout = 10000; // 超时计数器
    do
    {
        status = NRF24L01_Read_Reg(STATUS);
        if (status & (TX_DS | MAX_RT))
        {
            break;
        }
        timeout--;
    } while (timeout > 0);
    
    /* 5、检查发送结果 */
    if (status & TX_DS)
    {
        /* 发送成功 */
        NRF24L01_Write_Reg(STATUS, status); // 清除状态标志
        return 0;
    }
    else if (status & MAX_RT)
    {
        /* 达到最大重传次数 */
        NRF24L01_Write_Cmd(FLUSH_TX, 0x00); // 清空TX FIFO
        NRF24L01_Write_Reg(STATUS, 0x10); // 清除状态标志
        return 1;
    }
    else
    {
        /* 发送超时 */
        return 1;
    }
}

/**
 * @brief NRF24L01接收数据
 * @param rx_buf: 接收数据缓冲区
 * @return uint8_t: 接收状态，0-接收到数据，1-未接收到数据
 * @note 接收数据包并检查接收状态
 */
uint8_t NRF24L01_RxPacket(uint8_t *rx_buf)
{
    uint8_t status;
    
    /* 1、读取状态寄存器 */
    status = NRF24L01_Read_Reg(STATUS);
    
    /* 2、检查是否有数据接收 */
    if (status & RX_DR)
    {
        /* 3、读取接收数据 */
        uint8_t i;
        NRF24L01_CSN_LOW;
        Driver_SPI_SwapByte(RD_RX_PLOAD);
        for (i = 0; i < TX_PLOAD_WIDTH; i++)
        {
            rx_buf[i] = Driver_SPI_SwapByte(0);
        }
        NRF24L01_CSN_HIGH;
        /* 4、清除接收完成标志 */
        NRF24L01_Write_Reg(STATUS, 0x40);
        
        /* 5、清空RX FIFO */
        NRF24L01_Write_Cmd(FLUSH_RX, 0x00);
        /*!失恋判断逻辑*/
        connect_flag=0;
        /* 6、测试NRF24L01通信*/
        //  for(uint8_t i;i<TX_PLOAD_WIDTH;i++)
        // {
        //     printf("receive[%d]=%02x\r\n",i,rx_buf[i]);
        // }
        return 0; // 接收成功
    }
    else
    {
        return 1; // 未接收到数据
    }
}

/**
 * @brief NRF24L01检查通信状态
 * @return uint8_t: 通信状态，0-通信正常，1-通信异常
 * @note 检查NRF24L01模块是否能正常通信，包括寄存器读写测试
 */
uint8_t NRF24L01_Check(void)
{
    uint8_t write_data, read_data;
    /*运行提示*/
    printf("2.4G check start...");
    /* 1. 测试CONFIG寄存器读写 */
    write_data = 0x0C; // 上电，CRC使能，8位CRC
    NRF24L01_Write_Reg(CONFIG, write_data);
    read_data = NRF24L01_Read_Reg(CONFIG);
    
    /* 检查写入和读取的值是否一致 */
    if (read_data != write_data)
    {
        return 1; // 通信异常
    }
    
    /* 2. 测试RF_CH寄存器读写 */
    write_data = 40; // 测试通道40
    NRF24L01_Write_Reg(RF_CH, write_data);
    read_data = NRF24L01_Read_Reg(RF_CH);
    
    /* 检查写入和读取的值是否一致 */
    if (read_data != write_data)
    {
        return 1; // 通信异常
    }
    
    /* 3. 测试SETUP_AW寄存器读写 */
    write_data = 0x03; // 5字节地址宽度
    NRF24L01_Write_Reg(SETUP_AW, write_data);
    read_data = NRF24L01_Read_Reg(SETUP_AW);
    
    /* 检查写入和读取的值是否一致 */
    if (read_data != write_data)
    {
        return 1; // 通信异常
    }
    
    /* 4. 检查芯片是否响应（读取CONFIG寄存器，不应为0xFF或0x00） */
    read_data = NRF24L01_Read_Reg(CONFIG);
    if (read_data == 0xFF || read_data == 0x00)
    {
        return 1; // 芯片无响应
    }
    
    /* 5. 恢复原始配置 */
    NRF24L01_Write_Reg(CONFIG, 0x0C);     // 恢复配置
    NRF24L01_Write_Reg(RF_CH, MY_RF_CH);  // 恢复RF通道
    NRF24L01_Write_Reg(SETUP_AW, 0x03);   // 恢复地址宽度
    /*检查完成提示*/
    printf("2.4G check ok...");
    return 0; // 通信正常
}

/**
 * @brief NRF24L01获取状态
 * @return uint8_t: 状态寄存器值
 * @note 读取并返回当前状态寄存器值
 */
uint8_t NRF24L01_GetStatus(void)
{
    return NRF24L01_Read_Reg(STATUS);
}

/**
 * @brief NRF24L01清空FIFO
 * @note 清空发送和接收FIFO缓冲区
 */
void NRF24L01_ClearFIFO(void)
{
    NRF24L01_Write_Cmd(FLUSH_TX, 0x00);
    NRF24L01_Write_Cmd(FLUSH_RX, 0x00);
}

/**
 * @brief NRF24L01设置RF通道
 * @param channel: RF通道号 (0-125)
 * @note 设置NRF24L01的工作频率通道
 */
void NRF24L01_SetChannel(uint8_t channel)
{
    if (channel > 125)
    {
        channel = 125; // 限制通道范围
    }
    NRF24L01_Write_Reg(RF_CH, channel);
}

/**
 * @brief NRF24L01设置发射功率
 * @param power: 发射功率 (0-3)
 * @note 设置NRF24L01的发射功率级别
 *       0: -18dBm, 1: -12dBm, 2: -6dBm, 3: 0dBm
 */
void NRF24L01_SetPower(uint8_t power)
{
    uint8_t rf_setup;
    
    if (power > 3)
    {
        power = 3; // 限制功率范围
    }
    
    rf_setup = NRF24L01_Read_Reg(RF_SETUP);
    rf_setup &= 0xF9; // 清除功率位
    rf_setup |= (power << 1); // 设置功率位
    NRF24L01_Write_Reg(RF_SETUP, rf_setup);
}

/**
 * @brief NRF24L01设置数据传输率
 * @param data_rate: 数据传输率 (0-2)
 * @note 设置NRF24L01的数据传输速率
 *       0: 1Mbps, 1: 2Mbps, 2: 250kbps
 */
void NRF24L01_SetDataRate(uint8_t data_rate)
{
    uint8_t rf_setup;
    
    if (data_rate > 2)
    {
        data_rate = 0; // 默认1Mbps
    }
    
    rf_setup = NRF24L01_Read_Reg(RF_SETUP);
    rf_setup &= 0xD7; // 清除数据率位
    rf_setup |= (data_rate << 3); // 设置数据率位
    NRF24L01_Write_Reg(RF_SETUP, rf_setup);
}
