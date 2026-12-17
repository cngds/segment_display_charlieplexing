/*******************(C) COPYRIGHT 2019 Masses-Chip ******************************
;* File Name    : SEGMENT_DISPLAY.C
;* Description  : 数码管驱动程序（查理复用 / Charlieplexing）
;* Version      : V1.02
;* Date         : 2025/01/08
;********************************************************************************
;数码管驱动说明：引脚定义可修改宏
;注意：修改IO口只需修改宏定义
;-------------------------------------------------------------------------------
;本文件实现：用 5 个 IO 脚，驱动一块 3 位 7 段 + 2 图标的数码管（共 18 个 LED）。
;
;【核心思想】查理复用（Charlieplexing）
;   每个 LED 的两端都直接接在两个 IO 脚上，不接电源、不接地。
;   点亮某颗 LED = 一个脚推高（阳极）+ 另一个脚拉低（阴极）+ 其余脚全部高阻态。
;   N 个脚最多挂 N*(N-1) 个位置：5 脚 = 20 个位置，够装 18 段。
;   高阻脚不导通、不形成回路，所以不会误亮别的 LED——这是三态（高/低/高阻）换 IO 的关键。
;
;【设计思路】编码与扫描两层分离
;   编码层 SEGMENT_DISPLAY()：把"要显示的数字/图标"翻译成一张掩码表，不碰 IO；
;   扫描层 apply_anode_output_mask()：把掩码表刷成 IO 动作，不关心显示的是什么内容。
;   两层之间只靠全局数组 anode_output_mask[5] 衔接，互不干扰。
;
;【数据结构】anode_output_mask[5]
;   下标 0~4          = 5 个脚，轮流当"阳极"（推高）；
;   每字节 bit0~bit4  = 另外 5 个脚，bit=1 表示该脚"拉低当阴极"。
;   于是"点亮哪盏灯"被抽象成"哪两个脚、哪个方向"，全部显示逻辑退化为对这张表做 OR 运算。
;
;【扫描结构】状态机
;   apply_anode_output_mask() 每次只扫一个阳极，5 次调用轮完一帧。
;   每个阳极固定点亮 1ms、5ms 一轮 = 200Hz，亮度由结构保证，不随调用频率抖动。
;
;【依赖说明】本文件不是独立可编译单元，依赖：
;   COMMON.H / m8p625.h     —— 芯片寄存器、基本类型
;   底层 LED 引脚宏 _PIN_LCD_C1~C5 及其 _OUT/_IN（见旧版 Led.C）
;   DATA.H 中的全局变量：uMainLoop, uVBat, uBlinkCount, b_Disp_VBat,
;       b_LowBatBlink, b_Sleep_Flag, b_SetTempMode, b_HeatingEn, uTempLevel,
;       uVBatD_H/T/O, uTempD_H/T/O, g_uTgtD_H/T/O[]
;-------------------------------------------------------------------------------
*******************************************************************************/
#include "COMMON.H"
#include "m8p625.h"

// ============================================================================
// 数码管引脚宏定义 —— 修改此处适配不同 IO 口
// ----------------------------------------------------------------------------
// 5 个 IO 脚就是查理复用的 5 个节点，LED 全部挂在"两两之间"。
// 每个脚都要能在三种状态间切换：
//   输出高(1) = 当阳极；输出低(0) = 当阴极；高阻态(输入) = 旁观不导通。
// SEG_PINn_SET(v)  把第 n 脚设成输出并写电平 v；SEG_PINn_FLOAT() 把第 n 脚设成高阻。
// ============================================================================

// 数码管1脚对应 _PIN_LCD_C1 (IOB0)
#define SEG_PIN1_SET(v)   { _PIN_LCD_C1 = (v); _PIN_LCD_C1_OUT; }
#define SEG_PIN1_FLOAT()  { _PIN_LCD_C1_IN; }

// 数码管2脚对应 _PIN_LCD_C2 (IOA3)
#define SEG_PIN2_SET(v)   { _PIN_LCD_C2 = (v); _PIN_LCD_C2_OUT; }
#define SEG_PIN2_FLOAT()  { _PIN_LCD_C2_IN; }

// 数码管3脚对应 _PIN_LCD_C3 (IOB4)
#define SEG_PIN3_SET(v)   { _PIN_LCD_C3 = (v); _PIN_LCD_C3_OUT; }
#define SEG_PIN3_FLOAT()  { _PIN_LCD_C3_IN; }

// 数码管4脚对应 _PIN_LCD_C4 (IOB5)
#define SEG_PIN4_SET(v)   { _PIN_LCD_C4 = (v); _PIN_LCD_C4_OUT; }
#define SEG_PIN4_FLOAT()  { _PIN_LCD_C4_IN; }

// 数码管5脚对应 _PIN_LCD_C5 (IOB6)
#define SEG_PIN5_SET(v)   { _PIN_LCD_C5 = (v); _PIN_LCD_C5_OUT; }
#define SEG_PIN5_FLOAT()  { _PIN_LCD_C5_IN; }

// ============================================================================
// 数码管矩阵扫描引擎 —— 查理复用（掩码方案）
// ============================================================================

// ----------------------------------------------------------------------------
// 核心数据结构：anode_output_mask[5]
// ----------------------------------------------------------------------------
// 这是整套驱动的"地基"，一张 5 字节的掩码表，同时承载两层含义：
//   * 数组下标 0~4  = 5 个脚，轮流当"阳极"（推高）；
//   * 每字节 bit0~bit4 = 另外 5 个脚，bit=1 表示该脚"拉低当阴极"。
//
// 读法示例：anode_output_mask[2] 的 bit3 = 1，直译 = "脚 3 推高、脚 4 拉低，
//   夹在它们之间的那颗 LED 点亮"。
//
// 【段位命名规则】字母 = 7 段的段名（A~G），数字 = 第几位，K = 图标：
//   * 数字 1/2/3 = 百位/十位/个位；所以 B2 = 十位的 B 段，A3 = 个位的 A 段。
//   * 百位只保留 B1/C1 两段（专门显示"1"），十位/个位是完整 7 段。
//   * K1、K2 = 两个图标 LED。
//
// 【18 段 → 引脚对 完整映射】（阳极脚 → 阴极脚）：
//   百位 : B1 = 脚3→脚4     C1 = 脚2→脚4
//   十位 : A2 = 脚2→脚3     B2 = 脚3→脚2     C2 = 脚4→脚3
//          D2 = 脚4→脚2     E2 = 脚5→脚2     F2 = 脚5→脚3     G2 = 脚5→脚4
//   个位 : A3 = 脚1→脚2     B3 = 脚2→脚1     C3 = 脚1→脚3
//          D3 = 脚3→脚1     E3 = 脚1→脚4     F3 = 脚4→脚1     G3 = 脚5→脚1
//   图标 : K1 = 脚3→脚5     K2 = 脚2→脚5
//
//   注意 A3(脚1→脚2) 和 B3(脚2→脚1) 是同一对脚上的正反两颗 LED ——
//   谁当阳极决定亮哪颗，这正是"5 脚能挂 20 个位置"的由来。
//
// 按 5 字节 × 5 bit 展开成 5×5 矩阵（行=阳极脚，列 bit=阴极脚）：
//   [0]bit0=无效,1=A3,2=C3,3=E3,4=无效
//   [1]bit0=B3,1=无效,2=A2,3=C1,4=K2
//   [2]bit0=D3,1=B2,2=无效,3=B1,4=K1
//   [3]bit0=F3,1=D2,2=C2,3=无效,4=无效
//   [4]bit0=G3,1=E2,2=F2,3=G2,4=无效
//   （对角线"无效" = 阳极和阴极是同一个脚，自己推高又拉低没有意义）
// ----------------------------------------------------------------------------
unsigned char anode_output_mask[5] = {0x00, 0x00, 0x00, 0x00, 0x00};

// ============================================================================
// 公共函数实现
// ============================================================================

// ----------------------------------------------------------------------------
// 数码管全灭：5 个脚全部设成高阻态。
// 高阻脚既不推高也不拉低，任何 LED 两端都没有压差，因此整屏熄灭。
// ----------------------------------------------------------------------------
void SEGMENT_ALL_OFF(void) {
    SEG_PIN1_FLOAT();
    SEG_PIN2_FLOAT();
    SEG_PIN3_FLOAT();
    SEG_PIN4_FLOAT();
    SEG_PIN5_FLOAT();
}

// ----------------------------------------------------------------------------
// 数码管 GPIO 初始化：
//   1. 调底层 _LED_INIT() 统一配置引脚（与旧版 Led.C 保持一致）；
//   2. 所有脚置高阻，上电默认全灭，避免初始化瞬间乱闪。
// ----------------------------------------------------------------------------
void SEGMENT_GPIO_INIT(void) {
    // 使用旧版 LED 硬件初始化，确保引脚配置一致
    _LED_INIT();

    // 所有数码管引脚设为高阻态，全灭
    SEGMENT_ALL_OFF();
}

// ----------------------------------------------------------------------------
// 【编码层】把"要显示的内容"翻译成掩码表 anode_output_mask[]。
// 本函数只算掩码、不碰 IO；真正的 IO 输出由 apply_anode_output_mask() 完成。
//
// 参数：
//   h / t / o : 百位 / 十位 / 个位，各 0~9；h >= 200 表示清屏熄灭。
//   led       : 图标控制，0=全灭 1=全亮 2=只亮图标2 3=只亮图标1。
//
// 设计要点：
//   1) 三位数字由上层预计算好直接传参，函数内不做 /100、%10 ——
//      8 位 MCU 没有硬件除法器，除法费 ROM 又慢。
//   2) 每个数字 = 一组 bit 置位：按上面的段位映射表，把对应段 OR 进局部掩码。
//   3) 先写局部变量 mask0~mask4，末尾才一次性写回全局数组 ——
//      因为扫描层在 1ms 定时里随时可能读到 anode_output_mask[]，
//      中途改一半就会读到"半个数字"的脏数据，造成显示撕裂。
//   4) h >= 200 清屏熄灭：直接跳过所有段位、一屏清空，闪烁要灭时传 200 以上即可。
// ----------------------------------------------------------------------------
void SEGMENT_DISPLAY(unsigned char h, unsigned char t, unsigned char o, unsigned char led) {
    unsigned char mask0, mask1, mask2, mask3, mask4;

    // 初始化所有局部掩码为 0（先积累到局部，末尾才原子写回全局）
    mask0 = 0x00;
    mask1 = 0x00;
    mask2 = 0x00;
    mask3 = 0x00;
    mask4 = 0x00;

    // h >= 200：清屏熄灭（用于闪烁的"灭"半周期），不显示任何数字
    if (h < 200) {
        // ---------- 百位：只显示 0 或 1（点亮 B1 和 C1 两段） ----------
        if (h == 1) {
            mask2 |= 0x08;  // B1 段（脚3→脚4，落在 mask[2] bit3）
            mask1 |= 0x08;  // C1 段（脚2→脚4，落在 mask[1] bit3）
        }

        // ---------- 十位：数字 0~9 的段位掩码 ----------
        // 特殊处理：百位和十位都为 0 时，不显示十位（消隐前导 0）
        if (h == 0 && t == 0) {
            t = 10;  // 设成 0~9 之外的值，走 default 分支 = 不显示任何段
        }

        switch (t)
        {
        case 0:
            // 数字 0：A2 B2 C2 D2 E2 F2
            mask1 |= 0x04;  // A2 段 (脚2→脚3, bit2)
            mask2 |= 0x02;  // B2 段 (脚3→脚2, bit1)
            mask3 |= 0x06;  // C2 段 (bit2) + D2 段 (bit1)
            mask4 |= 0x06;  // E2 段 (bit1) + F2 段 (bit2)
            break;
        case 1:
            // 数字 1：B2 C2
            mask2 |= 0x02;  // B2 段 (bit1)
            mask3 |= 0x04;  // C2 段 (bit2)
            break;
        case 2:
            // 数字 2：A2 B2 D2 E2 G2
            mask1 |= 0x04;  // A2 段 (bit2)
            mask2 |= 0x02;  // B2 段 (bit1)
            mask3 |= 0x02;  // D2 段 (bit1)
            mask4 |= 0x0A;  // E2 段 (bit1) + G2 段 (bit3)
            break;
        case 3:
            // 数字 3：A2 B2 C2 D2 G2
            mask1 |= 0x04;  // A2 段 (bit2)
            mask2 |= 0x02;  // B2 段 (bit1)
            mask3 |= 0x06;  // C2 段 (bit2) + D2 段 (bit1)
            mask4 |= 0x08;  // G2 段 (bit3)
            break;
        case 4:
            // 数字 4：B2 C2 F2 G2
            mask2 |= 0x02;  // B2 段 (bit1)
            mask3 |= 0x04;  // C2 段 (bit2)
            mask4 |= 0x0C;  // F2 段 (bit2) + G2 段 (bit3)
            break;
        case 5:
            // 数字 5：A2 C2 D2 F2 G2
            mask1 |= 0x04;  // A2 段 (bit2)
            mask3 |= 0x06;  // C2 段 (bit2) + D2 段 (bit1)
            mask4 |= 0x0C;  // F2 段 (bit2) + G2 段 (bit3)
            break;
        case 6:
            // 数字 6：A2 C2 D2 E2 F2 G2
            mask1 |= 0x04;  // A2 段 (bit2)
            mask3 |= 0x06;  // C2 段 (bit2) + D2 段 (bit1)
            mask4 |= 0x0E;  // E2 段 (bit1) + F2 段 (bit2) + G2 段 (bit3)
            break;
        case 7:
            // 数字 7：A2 B2 C2
            mask1 |= 0x04;  // A2 段 (bit2)
            mask2 |= 0x02;  // B2 段 (bit1)
            mask3 |= 0x04;  // C2 段 (bit2)
            break;
        case 8:
            // 数字 8：A2 B2 C2 D2 E2 F2 G2
            mask1 |= 0x04;  // A2 段 (bit2)
            mask2 |= 0x02;  // B2 段 (bit1)
            mask3 |= 0x06;  // C2 段 (bit2) + D2 段 (bit1)
            mask4 |= 0x0E;  // E2 段 (bit1) + F2 段 (bit2) + G2 段 (bit3)
            break;
        case 9:
            // 数字 9：A2 B2 C2 D2 F2 G2
            mask1 |= 0x04;  // A2 段 (bit2)
            mask2 |= 0x02;  // B2 段 (bit1)
            mask3 |= 0x06;  // C2 段 (bit2) + D2 段 (bit1)
            mask4 |= 0x0C;  // F2 段 (bit2) + G2 段 (bit3)
            break;
        default:
            // t 为 10 或其他非 0~9 值：不显示任何段（消隐）
            break;
        }

        // ---------- 个位：数字 0~9 的段位掩码 ----------
        switch (o)
        {
        case 0:
            // 数字 0：A3 B3 C3 D3 E3 F3（不点 G3）
            mask0 |= 0x0E;  // A3 段 (bit1) + C3 段 (bit2) + E3 段 (bit3)
            mask1 |= 0x01;  // B3 段 (bit0)
            mask2 |= 0x01;  // D3 段 (bit0)
            mask3 |= 0x01;  // F3 段 (bit0)
            break;
        case 1:
            // 数字 1：B3 C3
            mask1 |= 0x01;  // B3 段 (bit0)
            mask0 |= 0x04;  // C3 段 (bit2)
            break;
        case 2:
            // 数字 2：A3 B3 D3 E3 G3
            mask0 |= 0x0A;  // A3 段 (bit1) + E3 段 (bit3)
            mask1 |= 0x01;  // B3 段 (bit0)
            mask2 |= 0x01;  // D3 段 (bit0)
            mask4 |= 0x01;  // G3 段 (bit0)
            break;
        case 3:
            // 数字 3：A3 B3 C3 D3 G3
            mask0 |= 0x06;  // A3 段 (bit1) + C3 段 (bit2)
            mask1 |= 0x01;  // B3 段 (bit0)
            mask2 |= 0x01;  // D3 段 (bit0)
            mask4 |= 0x01;  // G3 段 (bit0)
            break;
        case 4:
            // 数字 4：B3 C3 F3 G3
            mask1 |= 0x01;  // B3 段 (bit0)
            mask0 |= 0x04;  // C3 段 (bit2)
            mask3 |= 0x01;  // F3 段 (bit0)
            mask4 |= 0x01;  // G3 段 (bit0)
            break;
        case 5:
            // 数字 5：A3 C3 D3 F3 G3
            mask0 |= 0x06;  // A3 段 (bit1) + C3 段 (bit2)
            mask2 |= 0x01;  // D3 段 (bit0)
            mask3 |= 0x01;  // F3 段 (bit0)
            mask4 |= 0x01;  // G3 段 (bit0)
            break;
        case 6:
            // 数字 6：A3 C3 D3 E3 F3 G3
            mask0 |= 0x0E;  // A3 段 (bit1) + C3 段 (bit2) + E3 段 (bit3)
            mask2 |= 0x01;  // D3 段 (bit0)
            mask3 |= 0x01;  // F3 段 (bit0)
            mask4 |= 0x01;  // G3 段 (bit0)
            break;
        case 7:
            // 数字 7：A3 B3 C3
            mask0 |= 0x06;  // A3 段 (bit1) + C3 段 (bit2)
            mask1 |= 0x01;  // B3 段 (bit0)
            break;
        case 8:
            // 数字 8：A3 B3 C3 D3 E3 F3 G3
            mask0 |= 0x0E;  // A3 段 (bit1) + C3 段 (bit2) + E3 段 (bit3)
            mask1 |= 0x01;  // B3 段 (bit0)
            mask2 |= 0x01;  // D3 段 (bit0)
            mask3 |= 0x01;  // F3 段 (bit0)
            mask4 |= 0x01;  // G3 段 (bit0)
            break;
        case 9:
            // 数字 9：A3 B3 C3 D3 F3 G3（不点 E3）
            mask0 |= 0x06;  // A3 段 (bit1) + C3 段 (bit2)
            mask1 |= 0x01;  // B3 段 (bit0)
            mask2 |= 0x01;  // D3 段 (bit0)
            mask3 |= 0x01;  // F3 段 (bit0)
            mask4 |= 0x01;  // G3 段 (bit0)
            break;
        default:
            // 不会发生，因为 o 由上层保证是 0~9
            break;
        }
    } // endif h < 200

    // ---------- 图标：也是两个 LED，和普通段一样落进掩码表，无特殊待遇 ----------
    // K1 在 mask2 bit4（脚3→脚5），K2 在 mask1 bit4（脚2→脚5）
    switch (led) {
        case 1:  // 全亮：K1 和 K2 都亮
            mask2 |= 0x10;  // K1 图标 - bit4
            mask1 |= 0x10;  // K2 图标 - bit4
            break;
        case 2:  // 只亮图标 2（K2）
            mask1 |= 0x10;  // K2 图标 - bit4
            break;
        case 3:  // 只亮图标 1（K1）
            mask2 |= 0x10;  // K1 图标 - bit4
            break;
        default: // 全灭：不设置任何图标位
            break;
    }

    // 一次性原子写回全局掩码表，供扫描层读取
    anode_output_mask[0] = mask0;
    anode_output_mask[1] = mask1;
    anode_output_mask[2] = mask2;
    anode_output_mask[3] = mask3;
    anode_output_mask[4] = mask4;
}

// ----------------------------------------------------------------------------
// 闪烁时间基（基于上层 uBlinkTimer 计数器的某个 bit 判断"熄灭半周期"）：
//   BLINK_LOWBAT_OFF  —— bit5：低电量闪烁的熄灭期（约 512ms 半周期）
//   BLINK_SYMBOL_OFF  —— bit4：设置/加热符号闪烁的熄灭期（约 256ms 半周期）
// ----------------------------------------------------------------------------
#define BLINK_LOWBAT_OFF   ((uBlinkTimer & 0x20) == 0)  // bit5 = 0 时为熄灭期
#define BLINK_SYMBOL_OFF   ((uBlinkTimer & 0x10) == 0)  // bit4 = 0 时为熄灭期

// ----------------------------------------------------------------------------
// 数码管扫描状态变量：当前扫描到的"阳极脚"索引（0~4 循环）。
// 状态机靠它记住"这一帧扫到哪了"，下次调用接着往下扫。
// ----------------------------------------------------------------------------
static unsigned char scan_anode_index = 0;

// ----------------------------------------------------------------------------
// 【扫描层】把掩码表刷成 IO 动作 —— 状态机版本，每次调用只扫一个阳极。
// 由 1ms 定时器调用：5 次调用 = 一个完整显示帧（5ms），即 200Hz 刷新。
//
// 四步：
//   1) 全脚高阻，清掉上一帧残留；
//   2) 当前脚（scan_anode_index）推高当阳极；
//   3) 读 anode_output_mask[当前脚]，把 bit=1 的脚拉低当阴极；
//   4) 索引 +1 轮转（到 5 归 0）。
//
// 为什么用状态机而不是一次 for 循环扫完 5 个：
//   * 每个阳极固定点亮 1ms，亮度由结构保证，不随调用频率抖动；
//   * 每次只做 1/5 的工作量，阻塞时间短，适合放进 1ms 定时中断。
// ----------------------------------------------------------------------------
void apply_anode_output_mask(void) {
    unsigned char j;     // 阴极脚索引（遍历 bit0~bit4）
    unsigned char mask;  // 当前阳极脚对应的掩码字节

    // 1. 全脚高阻，避免信号混乱
    SEGMENT_ALL_OFF();

    // 2. 当前脚推高当阳极
    switch (scan_anode_index) {
        case 0: SEG_PIN1_SET(1); break;
        case 1: SEG_PIN2_SET(1); break;
        case 2: SEG_PIN3_SET(1); break;
        case 3: SEG_PIN4_SET(1); break;
        case 4: SEG_PIN5_SET(1); break;
    }

    // 3. 按掩码拉低阴极：bit=1 的脚拉低，点亮夹在"阳极↔该脚"之间的 LED
    mask = anode_output_mask[scan_anode_index];
    for (j = 0; j < 5; j++) {
        if ((mask >> j) & 0x01) {
            // 对角线跳过：阴极脚 == 阳极脚时，自己给自己既推高又拉低无意义，还可能烧 IO
            if (j == scan_anode_index) continue;
            // 位为 1：该脚拉低当阴极
            switch (j) {
                case 0: SEG_PIN1_SET(0); break;
                case 1: SEG_PIN2_SET(0); break;
                case 2: SEG_PIN3_SET(0); break;
                case 3: SEG_PIN4_SET(0); break;
                case 4: SEG_PIN5_SET(0); break;
            }
        }
        // 位为 0：该脚保持高阻态，不用动
    }

    // 4. 轮转到下一个阳极脚
    scan_anode_index++;
    if (scan_anode_index >= 5) {
        scan_anode_index = 0;
    }
}

// ============================================================================
// 上层显示控制（移植自旧版 Led.C）
// 说明：以下是"用什么内容调用编码层"的应用逻辑，与底层的查理复用扫描正交。
//       原理讲解（编码/扫描）只需关注上面两个函数，这里决定"显示电量还是温度"。
// ============================================================================

// 静态变量（原 Led.C 中的静态变量）
static unsigned char uCycleDispCnt = 0; // 循环显示计数器（不加热时电量/温度轮换切换）
static unsigned char uBlinkTimer = 0;   // 闪烁计时器，模块内静态变量

// 显示初始化（替代 LedInit）
void Segment_Display_Init(void)
{
    // 数码管 GPIO 初始化（本文件的底层驱动）
    SEGMENT_GPIO_INIT();

    // 初始化静态变量
    uCycleDispCnt = 0;
    uBlinkTimer = 0;

    // 初始化全局显示标志（已在 DATA.H 中定义）
    b_Disp_VBat = 1;   // 默认显示电池电量
    b_LowBatBlink = 0; // 清除低电量闪烁标志
    uBlinkCount = 0;   // 清零闪烁计数器
}

// ============================================================================
// 显示处理，每 1ms 调用一次。功能：
//   1. 闪烁计时器（低电量闪烁计数 / 关机判断）
//   2. 每 256ms 决策显示模式（电量 / 温度 / 设置温度）
//   3. 根据显示模式 + 闪烁状态调用 SEGMENT_DISPLAY() 完成编码
//   4. 调用 apply_anode_output_mask() 完成一次查理复用阳极扫描
//
// 全局变量依赖（DATA.H）：uMainLoop, uVBat, uBlinkCount,
//   b_LowBatBlink, b_Sleep_Flag, b_Disp_VBat(1=电量/0=温度),
//   b_SetTempMode, b_HeatingEn, uTempLevel
// 预计算数字：uVBatD_H/T/O, uTempD_H/T/O, g_uTgtD_H/T/O[]
// ============================================================================
void Segment_Display_Proc(void)
{
    // ---------- 闪烁计时器：uMainLoop 每 8ms 触发一次 uBlinkTimer++ ----------
    if ((uMainLoop & 0x07) == 0)
    {
        uBlinkTimer++;

        // 每 512ms 低电量闪烁计数 +1，最多 3 次后判断是否关机
        if ((uBlinkTimer & 0x3F) == 0)
        {
            if (b_LowBatBlink && (uBlinkCount < 3))
            {
                uBlinkCount++;
                if (uBlinkCount >= 3)
                {
                    if (uVBat == 0)
                        b_Sleep_Flag = 1;
                }
            }
        }
    }

    // ---------- 每 256ms 决策显示内容（闪烁亮灭由下面第三部分实时判断） ----------
    if (!uMainLoop)
    {
        if (b_LowBatBlink && (uBlinkCount < 3))
        {
            // 低电量闪烁：强制显示电量，不被温度打断
            b_Disp_VBat = 1;
            uCycleDispCnt = 0;
        }
        else if (b_SetTempMode)
        {
            // 设置温度：只显示档位数字，不切换
            uCycleDispCnt = 0;
        }
        else
        {
            // 加热 → 固定显示温度；空闲 → 电量/温度约 3 秒轮换
            if (b_HeatingEn)
            {
                b_Disp_VBat = 0;
                uCycleDispCnt = 0;
            }
            else
            {
                uCycleDispCnt++;
                if (uCycleDispCnt >= 8)
                {
                    b_Disp_VBat = !b_Disp_VBat;
                    uCycleDispCnt = 0;
                }
            }
        }
    }

    // ---------- 用预计算数字直接传参（不在显示函数里做除法） ----------
    // led：0=灭 1=全亮 2=只亮图标2 3=只亮图标1
    // 闪烁：BLINK_SYMBOL_OFF(bit4,256ms)→设置/加热符号；BLINK_LOWBAT_OFF(bit5,512ms)→低电量

    // 分支 1：设置温度
    if (b_SetTempMode)
    {
        if (BLINK_SYMBOL_OFF)
        {
            SEGMENT_DISPLAY(255, 0, 0, 0);   // 熄灭半周期：清屏
        }
        else
        {
            SEGMENT_DISPLAY(g_uTgtD_H[uTempLevel],
                            g_uTgtD_T[uTempLevel],
                            g_uTgtD_O[uTempLevel],
                            3);
        }
    }
    // 分支 2：电量
    else if (b_Disp_VBat)
    {
        if (b_LowBatBlink && (uBlinkCount < 3) && BLINK_LOWBAT_OFF)
        {
            SEGMENT_DISPLAY(255, 0, 0, 0);   // 低电量熄灭半周期：清屏
        }
        else
        {
            SEGMENT_DISPLAY(uVBatD_H, uVBatD_T, uVBatD_O, 2);
        }
    }
    // 分支 3：温度
    else
    {
        // 图标 1 常亮；加热时图标 1 按 256ms 闪烁（数字本身不闪烁）
        SEGMENT_DISPLAY(uTempD_H, uTempD_T, uTempD_O,
            (b_HeatingEn && BLINK_SYMBOL_OFF) ? 0 : 3);
    }

    // 查理复用扫描：每次扫 1 个阳极（5 次轮完 = 200Hz）
    apply_anode_output_mask();
}

/*********************************END OF FILE************************************/
