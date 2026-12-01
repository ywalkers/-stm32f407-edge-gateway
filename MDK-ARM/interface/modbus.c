#include "modbus.h"
#include "w25q16.h"
#include <string.h>

/* ---------------- 寄存器 ---------------- */

/* 保持寄存器初值：测量值为 0，配置项给合理默认值 */
volatile int16_t mb_hold_reg[MB_REG_NUM] = {
    0,      /* TEMP     */
    0,      /* HUMI     */
    300,    /* ALARM_HI = 30.0°C */
    50,     /* ALARM_LO = 5.0°C  */
    2000,   /* PERIOD   = 2000ms */
    0,      /* ERRCNT   */
    0,      /* SEQ      */
    0,      /* TIME_HI  */
    0,      /* TIME_LO  */
};

/* 输入寄存器：测量值 + 通信统计，只读 */
volatile int16_t mb_input_reg[MB_IN_NUM] = { 0, 0, 0, 0, 0, 0 };

volatile uint8_t  mb_cfg_dirty        = 0;
volatile uint8_t  mb_cfg_save_pending = 0;
volatile uint8_t  mb_time_pending     = 0;

volatile uint16_t mb_err_crc   = 0;
volatile uint16_t mb_err_frame = 0;
volatile uint16_t mb_ok_cnt    = 0;

/* ---------------- 配置持久化 ---------------- */

/* W25Q16 布局：OTA staging 0x000000~0x000700，缓存 0x071000~0x0F2000，
 * 0x100000 之后空闲，取一个扇区存 Modbus 配置。 */
#define MB_CFG_ADDR    0x00100000UL
#define MB_CFG_MAGIC   0x4643424DU        /* "MBCF" */

typedef struct
{
    uint32_t magic;
    int16_t  alarm_hi;
    int16_t  alarm_lo;
    int16_t  period;
    int16_t  rsv;
    uint32_t crc;                         /* 上面 12 字节的 CRC16 */
} mb_cfg_t;

void Modbus_CfgLoad(void)
{
    mb_cfg_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    w25q16_read(MB_CFG_ADDR, &cfg, sizeof(cfg));

    if (cfg.magic != MB_CFG_MAGIC)                        return;   /* 首次上电，用默认值 */
    if (Modbus_CRC16((const uint8_t *)&cfg, sizeof(cfg) - 4U) != cfg.crc) return;  /* 数据损坏 */

    mb_hold_reg[MB_REG_ALARM_HI] = cfg.alarm_hi;
    mb_hold_reg[MB_REG_ALARM_LO] = cfg.alarm_lo;
    mb_hold_reg[MB_REG_PERIOD]   = cfg.period;

    mb_cfg_dirty = 1;     /* 让应用层把恢复出来的配置同步到边缘计算模块 */
}

uint8_t Modbus_CfgSave(void)
{
    mb_cfg_t cfg;

    cfg.magic    = MB_CFG_MAGIC;
    cfg.alarm_hi = mb_hold_reg[MB_REG_ALARM_HI];
    cfg.alarm_lo = mb_hold_reg[MB_REG_ALARM_LO];
    cfg.period   = mb_hold_reg[MB_REG_PERIOD];
    cfg.rsv      = 0;
    cfg.crc      = Modbus_CRC16((const uint8_t *)&cfg, sizeof(cfg) - 4U);

    /* 扇区擦除约 45ms、页写再几毫秒：只在参数真的变过时才做，
     * 由 Gateway_Cmd_Task 每 5 秒检查一次 pending 标志来触发。 */
    if (w25q16_erase_sector(MB_CFG_ADDR) != 0) return 0;
    if (w25q16_write(MB_CFG_ADDR, &cfg, sizeof(cfg)) != 0) return 0;

    return 1;
}

/* ---------------- CRC ---------------- */

uint16_t Modbus_CRC16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
            else              crc >>= 1;
        }
    }
    return crc;
}

/* ---------------- 响应构造 ---------------- */

/* 异常响应：地址 + (功能码|0x80) + 异常码 + CRC，返回 5 字节
 * 异常码：01 非法功能码  02 非法数据地址  03 非法数据值  04 从机故障 */
static uint16_t modbus_exception(uint8_t func, uint8_t code, uint8_t *resp)
{
    resp[0] = MODBUS_SLAVE_ADDR;
    resp[1] = (uint8_t)(func | 0x80);
    resp[2] = code;
    uint16_t crc = Modbus_CRC16(resp, 3);
    resp[3] = (uint8_t)(crc & 0xFF);       /* CRC 低字节在前 */
    resp[4] = (uint8_t)(crc >> 8);
    return 5;
}

/* 读寄存器通用实现：0x03 和 0x04 只是数据源不同，其余完全一样 */
static uint16_t modbus_read_regs(uint8_t func, const volatile int16_t *regs,
                                 uint16_t reg_cnt, const uint8_t *req, uint8_t *resp)
{
    uint16_t start = ((uint16_t)req[2] << 8) | req[3];
    uint16_t num   = ((uint16_t)req[4] << 8) | req[5];

    if (num == 0 || num > 125)                        /* 一帧最多 125 个寄存器 */
        return modbus_exception(func, 0x03, resp);
    if (start >= reg_cnt || (start + num) > reg_cnt)
        return modbus_exception(func, 0x02, resp);

    resp[0] = MODBUS_SLAVE_ADDR;
    resp[1] = func;
    resp[2] = (uint8_t)(num * 2);                     /* 字节数 = 寄存器数 * 2 */
    for (uint16_t i = 0; i < num; i++) {
        int16_t v = regs[start + i];
        resp[3 + i * 2] = (uint8_t)(v >> 8);          /* 高字节在前 */
        resp[4 + i * 2] = (uint8_t)(v & 0xFF);
    }

    uint16_t pos = 3 + num * 2;
    uint16_t crc = Modbus_CRC16(resp, pos);
    resp[pos]     = (uint8_t)(crc & 0xFF);            /* CRC 低字节在前 */
    resp[pos + 1] = (uint8_t)(crc >> 8);
    return pos + 2;
}

/* 写入值合法性检查：范围按物理意义定，防止主站写入离谱参数把设备搞坏 */
static uint8_t mb_val_ok(uint16_t addr, int16_t val)
{
    switch (addr) {
    case MB_REG_ALARM_HI: return (val > 0      && val <= 1000);   /* 0.1 ~ 100.0 °C */
    case MB_REG_ALARM_LO: return (val >= -400  && val <  1000);   /* -40.0 ~ 100.0 °C */
    case MB_REG_PERIOD:   return (val >= 100   && val <= 30000);  /* 100 ms ~ 30 s（int16_t 上限） */
    /* 时间戳高低位：任意 16 位组合都合法，有效性由应用层判 >= 2020-01-01 */
    case MB_REG_TIME_HI:
    case MB_REG_TIME_LO:  return 1;
    default:              return 0;
    }
}

/* 写入生效后的统一处理。
 * 时间寄存器不落盘 —— 每次上电主站会重新下发，没必要占用 Flash 擦写寿命。 */
static void mb_after_write(uint16_t addr)
{
    if (addr == MB_REG_TIME_HI || addr == MB_REG_TIME_LO) {
        mb_time_pending = 1;              /* 通知应用层调用 Time_Sync_Set */
        return;
    }
    mb_cfg_dirty        = 1;
    mb_cfg_save_pending = 1;
}

/* ---------------- 主处理 ---------------- */

uint16_t Modbus_Process(const uint8_t *req, uint16_t req_len, uint8_t *resp)
{
    /* 统计值同步到输入寄存器，主站用 0x04 能读到通信质量 */
    mb_input_reg[MB_IN_ERR_CRC]  = (int16_t)mb_err_crc;
    mb_input_reg[MB_IN_ERR_FRAME]= (int16_t)mb_err_frame;
    mb_input_reg[MB_IN_OK_CNT]   = (int16_t)mb_ok_cnt;
    mb_hold_reg[MB_REG_ERRCNT]   = (int16_t)(mb_err_crc + mb_err_frame);

    /* 最小帧：地址(1) + 功能码(1) + CRC(2) */
    if (req_len < 4) { mb_err_frame++; return 0; }
    if (req[0] != MODBUS_SLAVE_ADDR) return 0;   /* 不是发给自己的，不算错 */

    /* CRC 校验：帧尾 2 字节，低字节在前。
     * CRC 错的帧一律静默丢弃——帧可能被截断或不属于本从站，回异常反而会干扰总线。 */
    uint16_t crc_rx = ((uint16_t)req[req_len - 1] << 8) | req[req_len - 2];
    if (Modbus_CRC16(req, req_len - 2) != crc_rx) { mb_err_crc++; return 0; }

    uint8_t func = req[1];
    uint16_t n;

    switch (func) {
    case 0x03:   /* 读保持寄存器 */
        if (req_len != 8) { mb_err_frame++; return modbus_exception(func, 0x03, resp); }
        n = modbus_read_regs(func, mb_hold_reg, MB_REG_NUM, req, resp);
        break;

    case 0x04:   /* 读输入寄存器 */
        if (req_len != 8) { mb_err_frame++; return modbus_exception(func, 0x03, resp); }
        n = modbus_read_regs(func, mb_input_reg, MB_IN_NUM, req, resp);
        break;

    case 0x06: { /* 写单个保持寄存器 */
        if (req_len != 8) { mb_err_frame++; return modbus_exception(func, 0x03, resp); }

        uint16_t addr = ((uint16_t)req[2] << 8) | req[3];
        int16_t  val  = (int16_t)(((uint16_t)req[4] << 8) | req[5]);

        if (addr >= MB_REG_NUM || !MB_REG_WRITABLE(addr))
            return modbus_exception(func, 0x02, resp);   /* 地址越界或只读寄存器 */
        if (!mb_val_ok(addr, val))
            return modbus_exception(func, 0x03, resp);   /* 值超出允许范围 */

        mb_hold_reg[addr] = val;
        mb_after_write(addr);

        /* 0x06 的响应是「原样回显请求前 6 字节」+ 新 CRC，不是返回值 */
        memcpy(resp, req, 6);
        uint16_t crc = Modbus_CRC16(resp, 6);
        resp[6] = (uint8_t)(crc & 0xFF);
        resp[7] = (uint8_t)(crc >> 8);
        n = 8;
        break;
    }

    case 0x10: { /* 写多个保持寄存器 */
        /* 帧长：地址1 + 功能码1 + 起始2 + 数量2 + 字节数1 + 数据 + CRC2 */
        if (req_len < 9) { mb_err_frame++; return modbus_exception(func, 0x03, resp); }

        uint16_t addr  = ((uint16_t)req[2] << 8) | req[3];
        uint16_t num   = ((uint16_t)req[4] << 8) | req[5];
        uint8_t  bytes = req[6];

        if (num == 0 || num > 123)                          /* 规范上限 123 个寄存器 */
            return modbus_exception(func, 0x03, resp);
        if (bytes != (num * 2))                             /* 字节数必须和数量对上 */
            return modbus_exception(func, 0x03, resp);
        if (req_len != (uint16_t)(9 + bytes)) {             /* 帧长必须精确匹配 */
            mb_err_frame++;
            return modbus_exception(func, 0x03, resp);
        }
        if (addr >= MB_REG_NUM || ((uint32_t)addr + num) > MB_REG_NUM)
            return modbus_exception(func, 0x02, resp);

        /* 先全部校验、再统一写入：中途发现非法时不能留下"改了一半"的状态。
         * 主站可能一次写阈值+周期，写了一半失败会让设备跑在不一致的配置上。 */
        for (uint16_t i = 0; i < num; i++) {
            uint16_t a = (uint16_t)(addr + i);
            int16_t  v = (int16_t)(((uint16_t)req[7 + i * 2] << 8) | req[8 + i * 2]);
            if (!MB_REG_WRITABLE(a))  return modbus_exception(func, 0x02, resp);
            if (!mb_val_ok(a, v))     return modbus_exception(func, 0x03, resp);
        }

        for (uint16_t i = 0; i < num; i++) {
            uint16_t a = (uint16_t)(addr + i);
            mb_hold_reg[a] =
                (int16_t)(((uint16_t)req[7 + i * 2] << 8) | req[8 + i * 2]);
            mb_after_write(a);
        }

        /* 0x10 的响应：地址 + 功能码 + 起始地址 + 数量 + CRC，共 8 字节
         * （与 0x06 不同，不回显写入的数据） */
        memcpy(resp, req, 6);
        uint16_t crc = Modbus_CRC16(resp, 6);
        resp[6] = (uint8_t)(crc & 0xFF);
        resp[7] = (uint8_t)(crc >> 8);
        n = 8;
        break;
    }

    default:
        /* 不支持的功能码：按规范回异常帧 0x80|功能码 + 异常码 01 */
        n = modbus_exception(func, 0x01, resp);
        break;
    }

    if ((n > 0U) && (mb_ok_cnt < 0xFFFFU)) mb_ok_cnt++;
    return n;
}
