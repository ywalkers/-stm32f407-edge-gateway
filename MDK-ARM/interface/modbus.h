#ifndef __MODBUS_H__
#define __MODBUS_H__

#include <stdint.h>

/* ============================================================
 *  Modbus RTU 从站（RS485 侧）
 *
 *  两张表分开，符合 Modbus 规范的数据模型：
 *    保持寄存器（0x03 读 / 0x06 写）—— 可配置项，主站能改
 *    输入寄存器（0x04 读，只读）    —— 测量值与通信统计
 *
 *  0~1 号地址在两张表里都放了温湿度，是为了兼容早期的上位机程序。
 * ============================================================ */

#define MODBUS_SLAVE_ADDR   1        /* 本从站地址 */

/* ---------- 保持寄存器（可读写） ---------- */
#define MB_REG_TEMP         0        /* 温度，单位 0.1°C（26.0 -> 260），只读 */
#define MB_REG_HUMI         1        /* 湿度，单位 0.1%（66.5 -> 665），只读 */
#define MB_REG_ALARM_HI     2        /* 高温告警阈值，0.1°C，默认 300（30.0°C），可写 */
#define MB_REG_ALARM_LO     3        /* 低温告警阈值，0.1°C，默认 50（5.0°C），可写 */
#define MB_REG_PERIOD       4        /* 采集周期 ms，默认 2000，可写 */
#define MB_REG_ERRCNT       5        /* 通信错误计数，只读 */
#define MB_REG_SEQ          6        /* 采样序号：每次更新测量值 +1，只读 */
#define MB_REG_TIME_HI      7        /* Unix 时间戳 bit31..16，可写（主站下发时间） */
#define MB_REG_TIME_LO      8        /* Unix 时间戳 bit15..0，可写 */
#define MB_REG_NUM          9

/* 可写寄存器：2~4 是配置项，7~8 是时间戳。
 * 建议主站用 0x10 一次写 7+8，避免时间只更新一半。 */
#define MB_REG_WRITABLE(a)  (((a) >= MB_REG_ALARM_HI && (a) <= MB_REG_PERIOD) || \
                             ((a) >= MB_REG_TIME_HI  && (a) <= MB_REG_TIME_LO))

/* ---------- 输入寄存器（只读，0x04） ---------- */
#define MB_IN_TEMP          0        /* 温度，0.1°C */
#define MB_IN_HUMI          1        /* 湿度，0.1% */
#define MB_IN_ERR_CRC       2        /* CRC 校验失败次数 */
#define MB_IN_ERR_FRAME     3        /* 帧长/格式非法次数 */
#define MB_IN_OK_CNT        4        /* 成功响应次数（饱和在 65535） */
#define MB_IN_ALARM_STATE   5        /* 告警状态：0 正常 1 高温 2 低温 */
#define MB_IN_NUM           6

/* 保持寄存器（DataProc 写测量值，Modbus 从站读写配置项） */
extern volatile int16_t mb_hold_reg[MB_REG_NUM];

/* 输入寄存器（Modbus 从站内部维护，业务层也会写测量值） */
extern volatile int16_t mb_input_reg[MB_IN_NUM];

/* 配置被主站改写标志：应用层读到后应用配置并清零 */
extern volatile uint8_t mb_cfg_dirty;

/* 配置需要落盘标志：由定时任务检测后调用 Modbus_CfgSave() */
extern volatile uint8_t mb_cfg_save_pending;

/* 主站写了时间戳（寄存器 7/8），应用层据此调用 Time_Sync_Set() */
extern volatile uint8_t mb_time_pending;

/* ---------- 统计计数（0x04 可读） ---------- */
extern volatile uint16_t mb_err_crc;     /* CRC 错 */
extern volatile uint16_t mb_err_frame;   /* 帧格式错 */
extern volatile uint16_t mb_ok_cnt;      /* 成功响应 */

/* CRC16-Modbus（多项式 0xA001，初值 0xFFFF） */
uint16_t Modbus_CRC16(const uint8_t *data, uint16_t len);

/* 处理一帧 Modbus 请求，生成响应；返回响应字节数，0=不响应（地址不符/CRC错） */
uint16_t Modbus_Process(const uint8_t *req, uint16_t req_len, uint8_t *resp);

/* 上电加载配置（从 W25Q16 读，校验失败则用默认值） */
void Modbus_CfgLoad(void);

/* 保存配置到 W25Q16。返回 1 = 成功，0 = 失败 */
uint8_t Modbus_CfgSave(void);

#endif
