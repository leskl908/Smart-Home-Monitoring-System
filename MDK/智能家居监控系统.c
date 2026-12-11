/*============================================================================
  智能家居监控系统 v2  ——  Proteus 仿真配套程序 (Keil C51 / uVision4)
----------------------------------------------------------------------------
  芯片   : AT89C52     晶振 : 12MHz     存储模式 : Small
  工程   : 383716.pdsprj（已按《Proteus 搭建清单》画好的仿真图）

  对应仿真图的 9 个功能模块（编号与《Proteus 搭建清单》一致）：
    ① 最小系统  U1+X1+C1/C2+C3/R1/SW1+RP1   —— 复位、晶振、P0 上拉
    ② A/D 采集  U2 ADC0808                  —— 热敏/煤气/烟雾 三路模拟量
    ③ 人机      Q2+LS1、D2+R8、SW2+R9        —— 蜂鸣器、报警灯、布防按键
    ④ 串口      U7 COMPIM（2400 8N1）        —— 向上位机上报
    ⑤ 显示      U3 LM016L + RV1              —— 1602 液晶（4 位模式）
    ⑥ 温湿度    U4 DHT11 + R3                —— 单总线温湿度
    ⑦ 光照      U5 ADC0832 + RS1 + R4        —— 光敏电阻采样
    ⑧ 执行      U6 ULN2003A + M1 步进电机    —— 模拟排风扇
    ⑨ 执行      Q1 PNP + K1 继电器 + LAMP    —— 模拟空调开关

  引脚分配（与仿真图的 Wire Label 一一对应）：
    P0.0  LCD_RS          P0.1  LCD_E          P0.2~P0.5 LCD_D4~D7
    P0.6  DHT_DATA(4.7k 上拉)                   P0.7  RELAY(经 1k 驱动 PNP)
    P1.0  ADC0808 START(与 ALE 并联)   P1.1 ADC0808 EOC
    P1.2  ADC0808 CLK（定时器0 产生 20kHz）      P1.3/P1.4 ADC0808 A/B
    P1.5~P1.7 ULN2003A IN1~IN3                   P3.5  ULN2003A IN4
    P2.0~P2.7 ADC0808 OUT1~OUT8（数据口）
    P3.0/P3.1 UART RXD/TXD（→ COMPIM 2400 8N1）
    P3.2  KEY（低有效，布防/撤防）               P3.3  ADC0832 CLK
    P3.4  ADC0832 DI/DO（并接）                  P3.6  BEEP（经 1k 驱动 NPN）
    P3.7  LED
    ADC0808 OE=+5V 常使能，ADDC=GND，VREF(+)=VCC，VREF(-)=GND
    ADC0832 CS 固定接 GND（单器件总线），CH0 接光敏分压

  功能：
    1. DHT11 读温度/湿度（约 2s 一次，读时临时关 ADC 时钟中断，保证单总线时序）
    2. ADC0808 IN0 热敏电阻、IN1 煤气、IN2 烟雾（0~99 百分比）
    3. ADC0832 CH0 光敏电阻->光照 0~99
    4. 温度 > 30℃      -> 继电器吸合（空调灯 LAMP 亮）
       煤气/烟雾 > 60  -> 步进电机转（排风扇）+ 声光报警
       按键            -> 布防，有人闯入同样声光报警
    5. LCD1602 两行显示，串口定时向上位机上报一行
============================================================================*/
#include <reg52.h>
#include <intrins.h>

#define uchar unsigned char
#define uint  unsigned int

/*---------------- 响应速度可调参数（越小越快，改这里就够） ----------------*/
#define LOOP_DELAY_MS   30      /* 主循环延时，原 200ms           */
#define DHT_EVERY       20      /* 每 N 轮读一次 DHT11（>=1s）    */
#define REPORT_EVERY    20      /* 每 N 轮串口上报一次            */

/*---------------- 门限回差：防止在临界值附近反复通断 ----------------*/
#define GAS_HYST        5       /* 煤气/烟雾回差，60 开、55 才关   */
#define TEMP_HYST       1       /* 温度回差，30℃ 开、29℃ 才关     */

/*------------------------- 波特率 -----------------------------------------*/
/* 12MHz 下定时器1 方式2 只能产生很少几个准的波特率：
     2400 -> TH1=0xF3，实际 2403，误差 0.15%   <-- 用这个
     9600 -> TH1=0xFD，实际 10417，误差 8.5%  （会乱码，不能用）
   要跑 9600 请把晶振换成 11.0592MHz。
   仿真里 COMPIM 的 P_BAUDRATE 也必须设成 2400。 */
#define TH1_BAUD  0xF3          /* 2400bps @ 12MHz                    */

/*------------------------- 引脚定义 ---------------------------------------*/
sbit DHT_DAT = P0^6;            /* DHT11 单总线（P0 有 10k 排阻上拉）  */
sbit ADC_START = P1^0;          /* ADC0808 START，同时并联 ALE        */
sbit ADC_EOC   = P1^1;          /* ADC0808 转换结束                   */
sbit ADC_CLK   = P1^2;          /* 转换时钟，定时器0 中断翻转         */
sbit ADC_A     = P1^3;          /* 通道 A                             */
sbit ADC_B     = P1^4;          /* 通道 B（C 接地，只用 4 通道）      */
sbit M1 = P1^5;                 /* ULN2003A IN1                       */
sbit M2 = P1^6;                 /* ULN2003A IN2                       */
sbit M3 = P1^7;                 /* ULN2003A IN3                       */
sbit M4 = P3^5;                 /* ULN2003A IN4                       */
sbit L_CLK = P3^3;              /* ADC0832 CLK                        */
sbit L_DIO = P3^4;              /* ADC0832 DI/DO 并接                 */
sbit KEY  = P3^2;               /* 布防/撤防按键，低有效              */
sbit BEEP = P3^6;               /* 蜂鸣器（NPN 驱动）                 */
sbit LED  = P3^7;               /* 报警指示灯                         */

/* P0 影子寄存器：LCD 数据/RS/E、DHT11、继电器都在 P0，
   所有对 P0 的写都先改影子再整字节输出，避免读引脚造成干扰。 */
static uchar p0_sh = 0xC0;      /* P0.7=1 继电器断；P0.6=1 DHT11 释放 */

/*------------------------- 全局状态 ---------------------------------------*/
uchar temp = 0, humi = 0;       /* DHT11 温度(℃)/湿度(%RH)            */
uchar gas = 0, smoke = 0;       /* ADC0808 IN1/IN2 ，0~99             */
uchar ntc = 0;                 /* ADC0808 IN0 热敏通道，0~99         */
uchar light = 0;                /* ADC0832 CH0，0~99                  */
bit   dht_ok = 0;
uchar dht_err = 0;              /* 0=正常 1=无应答 2=响应不完整 3=位超时 4=校验错 */
uchar dht_raw[5] = {0,0,0,0,0};
bit   armed = 0;                /* 1=布防                             */
bit   fan_on = 0;               /* 步进电机（排风扇）                 */
uchar step_idx = 0;

#define TEMP_TH   30
#define GAS_TH    60
#define SMK_TH    60
#define LIGHT_TH  20

/*============================== 延时 =====================================*/
/* 12MHz，1 机器周期 = 1us */
void delay_x10us(uchar n)       /* 约 10us * n                        */
{
    while (n--) {
        _nop_(); _nop_(); _nop_(); _nop_();
        _nop_(); _nop_(); _nop_(); _nop_();
    }
}

void delay_ms(uint ms)          /* 约 1ms * ms                        */
{
    uint i;
    while (ms--) {
        for (i = 0; i < 110; i++) ;
    }
}

/*=========================== P0 输出辅助 =================================*/
void relay_set(bit on)
{
    if (on) p0_sh &= 0x7F;      /* PNP：低电平吸合                    */
    else    p0_sh |= 0x80;
    P0 = p0_sh;
}

void dht_low(void)  { p0_sh &= 0xBF; P0 = p0_sh; }
void dht_free(void) { p0_sh |= 0x40; P0 = p0_sh; }

/*=========================== LCD1602 驱动 ================================
  4 位模式：RS=P0.0  E=P0.1  D4~D7=P0.2~P0.5，RW 接地
  P0 无内部上拉，必须外接 10k 排阻（RESPACK-8）到 VCC
=========================================================================*/
void lcd_rs(bit d)
{
    if (d) p0_sh |= 0x01;
    else   p0_sh &= 0xFE;
}

void lcd_nib(uchar n)
{
    p0_sh = (uchar)((p0_sh & 0xC3) | ((n & 0x0F) << 2));
    P0 = p0_sh;                 /* 先送数据                           */
    p0_sh |= 0x02; P0 = p0_sh;  /* E = 1                              */
    _nop_(); _nop_(); _nop_(); _nop_();
    p0_sh &= 0xFD; P0 = p0_sh;  /* E = 0                              */
    _nop_(); _nop_();
}

void lcd_cmd(uchar c)
{
    lcd_rs(0);
    lcd_nib(c >> 4);
    lcd_nib(c & 0x0F);
    delay_ms(2);                    /* 清屏/归位类指令要 1.6ms 以上      */
}

void lcd_dat(uchar d)
{
    lcd_rs(1);
    lcd_nib(d >> 4);
    lcd_nib(d & 0x0F);
    delay_x10us(5);                 /* HD44780 每个字符要 37us 以上      */
}

void lcd_init(void)
{
    delay_ms(20);
    lcd_rs(0);
    lcd_nib(0x03); delay_ms(5);
    lcd_nib(0x03); delay_ms(1);
    lcd_nib(0x03); delay_ms(1);
    lcd_nib(0x02); delay_ms(1);     /* 进入 4 位模式                  */
    lcd_cmd(0x28);                  /* 4 位 2 行 5x8                  */
    lcd_cmd(0x0C);                  /* 开显示，无光标                 */
    lcd_cmd(0x06);                  /* 地址自增                       */
    lcd_cmd(0x01);                  /* 清屏                           */
    delay_ms(2);
}

void lcd_goto(uchar row, uchar col)
{
    lcd_cmd((uchar)((row ? 0xC0 : 0x80) + col));
}

void lcd_puts(char *s)
{
    while (*s) lcd_dat((uchar)*s++);
}

void lcd_num2(uchar v)              /* 0~99                               */
{
    uchar n = 0;
    while (v >= 10) { v -= 10; n++; }
    lcd_dat((uchar)('0' + n));
    lcd_dat((uchar)('0' + v));
}

/*=========================== ADC0808 驱动 ================================
  START 与 ALE 并接：上升沿锁存通道地址并启动转换
  OE=+5V 常使能，ADDC=GND（C 位固定 0）
=========================================================================*/
uchar adc0808_read(uchar ch)
{
    uchar v;
    uint  t;

    ADC_A = (bit)(ch & 0x01);
    ADC_B = (bit)((ch >> 1) & 0x01);

    ADC_START = 1;
    delay_x10us(1);
    ADC_START = 0;

    t = 200;                        /* 等 EOC 变低（开始转换）        */
    while (ADC_EOC && --t) ;
    t = 30000;                      /* 等 EOC 变高（转换结束）        */
    while (!ADC_EOC && --t) ;

    v = P2;                         /* OUT1~OUT8 接 P2.0~P2.7         */
    return v;
}

uchar adc_pct(uchar v)              /* 0~255 -> 0~99                      */
{
    return (uchar)(((uint)v * 25) >> 6);
}

/*=========================== ADC0832 驱动 ================================
 CS 固定接地；DI 与 DO 并接在 P3.4，发完 3 个控制位后释放总线收 8 位数据
=========================================================================*/
/* ADC0832 暂时不启用：CS 需要单独引脚控制，这里改用 ADC0808 的 IN3 采光敏 */
#if 0
uchar adc0832_read(void)
{
    uchar i, d1 = 0, d2 = 0;

    ADC_CS = 0;                       /* 片选下降沿：开始一次转换        */
    L_CLK = 0;
    L_DIO = 1;                      /* bit0 : 起始位 = 1              */
    L_CLK = 1; L_CLK = 0;
    L_DIO = 1;                      /* bit1 : SGL/DIFF = 1 单端        */
    L_CLK = 1; L_CLK = 0;
    L_DIO = 0;                      /* bit2 : ODD/SIGN = 0 -> CH0      */
    L_CLK = 1; L_CLK = 0;

    L_DIO = 1;                      /* 释放总线，改作 DO               */
    for (i = 0; i < 8; i++) {       /* 高位在前                        */
        L_CLK = 1; L_CLK = 0;
        d1 = (uchar)((d1 << 1) | (uchar)L_DIO);
    }
    for (i = 0; i < 8; i++) {       /* 低位在前，仅作校验比对          */
        d2 = (uchar)((d2 >> 1) | ((uchar)L_DIO << 7));
        L_CLK = 1; L_CLK = 0;
    }
    ADC_CS = 1;                       /* 片选拉高：复位内部移位寄存器    */
    return (d1 == d2) ? d1 : d1;
}

#endif

/*=========================== DHT11 驱动 =================================
 读一次约 20ms，期间关闭定时器0 中断（ADC 时钟暂停，不影响结果）
 返回 1 表示校验通过
=========================================================================*/
bit dht11_read(uchar *t, uchar *h)
{
    uchar i, b, cnt;
    uint  to;

    for (i = 0; i < 5; i++) dht_raw[i] = 0;
    dht_err = 0;

    ET0 = 0;                        /* 关 ADC 时钟中断                */

    dht_low();                      /* 主机拉低 >18ms                  */
    delay_ms(20);
    dht_free();
    delay_x10us(3);                 /* 约 30us                        */

    to = 20000;                     /* 等从机把总线拉低（应答）        */
    while (DHT_DAT && --to) ;
    if (to == 0) { dht_err = 1; ET0 = 1; return 0; }

    to = 20000;                     /* 应答低电平结束                  */
    while (!DHT_DAT && --to) ;
    if (to == 0) { dht_err = 2; ET0 = 1; return 0; }

    to = 20000;                     /* 应答高电平结束                  */
    while (DHT_DAT && --to) ;
    if (to == 0) { dht_err = 2; ET0 = 1; return 0; }

    for (i = 0; i < 5; i++) {       /* 40 位，5 字节                   */
        for (b = 0; b < 8; b++) {
            to = 20000;             /* 等每个 bit 的 50us 低电平结束   */
            while (!DHT_DAT && --to) ;
            if (to == 0) { dht_err = 3; ET0 = 1; return 0; }

            cnt = 0;                /* 测量高电平宽度（不再固定采样点）*/
            while (DHT_DAT) {
                cnt++;
                if (cnt > 200) break;
            }
            dht_raw[i] = (uchar)(dht_raw[i] << 1);
            if (cnt >= 6) dht_raw[i] |= 0x01;   /* 约 45us 以上判为 1 */
        }
    }

    ET0 = 1;

    if ((uchar)(dht_raw[0] + dht_raw[1] + dht_raw[2] + dht_raw[3]) != dht_raw[4]) {
        dht_err = 4;
        return 0;
    }

    *h = dht_raw[0];
    *t = dht_raw[2];
    return 1;
}

/*=========================== 步进电机 ===================================
 28BYJ-48 五线四相，经 ULN2003A 驱动，8 拍半步
=========================================================================*/
void step_off(void)
{
    M1 = 0; M2 = 0; M3 = 0; M4 = 0;
}

void step_one(uchar idx)
{
    switch (idx & 0x07) {
        case 0: M1 = 1; M2 = 0; M3 = 0; M4 = 0; break;
        case 1: M1 = 1; M2 = 1; M3 = 0; M4 = 0; break;
        case 2: M1 = 0; M2 = 1; M3 = 0; M4 = 0; break;
        case 3: M1 = 0; M2 = 1; M3 = 1; M4 = 0; break;
        case 4: M1 = 0; M2 = 0; M3 = 1; M4 = 0; break;
        case 5: M1 = 0; M2 = 0; M3 = 1; M4 = 1; break;
        case 6: M1 = 0; M2 = 0; M3 = 0; M4 = 1; break;
        default:M1 = 1; M2 = 0; M3 = 0; M4 = 1; break;
    }
}

void step_run(uchar n, bit dir)
{
    while (n--) {
        if (dir) { if (++step_idx > 7) step_idx = 0; }
        else     { if (step_idx == 0) step_idx = 7; else step_idx--; }
        step_one(step_idx);
        delay_ms(2);
    }
}

/*=========================== 蜂鸣器 / 指示灯 =============================*/
void beep(uint n)                   /* 约 2.8kHz，n 次翻转             */
{
    while (n--) {
        BEEP = 1; delay_x10us(15);
        BEEP = 0; delay_x10us(15);
    }
}

/*=========================== 串口（2400 8N1） ============================*/
void uart_tx(uchar c)
{
    SBUF = c;
    while (!TI) ;
    TI = 0;
}

void uart_str(char *s) { while (*s) uart_tx((uchar)*s++); }

void uart_num2(uchar v)
{
    uchar n = 0;
    while (v >= 10) { v -= 10; n++; }
    uart_tx((uchar)('0' + n));
    uart_tx((uchar)('0' + v));
}

void uart_report(void)
{
    uart_str("T="); uart_num2(temp);
    uart_str(" H="); uart_num2(humi);
    uart_str(" G="); uart_num2(gas);
    uart_str(" S="); uart_num2(smoke);
    uart_str(" L="); uart_num2(light);
    uart_str(" N="); uart_num2(ntc);
    uart_str(" A="); uart_num2((uchar)((armed ? 1 : 0) + (fan_on ? 2 : 0)));
    uart_tx(0x0D); uart_tx(0x0A);
}

/*=========================== 中断 ========================================*/
void timer0_isr(void) interrupt 1
{
    ADC_CLK = !ADC_CLK;             /* 给 ADC0808 提供约 20kHz 时钟     */
}

/*=========================== 显示 ========================================*/
void show(void)
{
    lcd_goto(0, 0);
    lcd_puts("T:");
    if (dht_ok) {
        lcd_num2(temp);
    } else {                        /* DHT 没读到时，温度位显示错误码 E1~E4 */
        lcd_dat('E');
        lcd_dat((uchar)('0' + dht_err));
    }
    lcd_puts("C H:");
    if (dht_ok) lcd_num2(humi); else lcd_puts("--");
    lcd_puts("%  ");

    lcd_goto(1, 0);                 /* 第二行始终显示三路模拟量        */
    lcd_puts("G:");
    lcd_num2(gas);
    lcd_puts(" S:");
    lcd_num2(smoke);
    lcd_puts(" L:");
    lcd_num2(light);
}

/*=========================== 初始化 ======================================*/
void init(void)
{
    TMOD = 0x22;                    /* T0 方式2：ADC 时钟；T1 方式2：波特率 */
    TH0  = 0xE8; TL0 = 0xE8;        /* 24us 翻转 -> 约 20kHz            */
    TH1  = TH1_BAUD; TL1 = TH1_BAUD; /* 2400bps @12MHz                   */
    SCON = 0x50;                    /* 串口方式1，允许接收              */
    TR1  = 1;
    TR0  = 1;
    ET0  = 1;
    EA   = 1;

    relay_set(0);
    BEEP = 0;
    LED  = 0;
    step_off();
    ADC_START = 0;
    ADC_A = 0; ADC_B = 0;
    L_CLK = 0;

    lcd_init();
}

/*=========================== 主函数 ======================================*/
void main(void)
{
    uchar alarm, loop_cnt = 0, key_last = 1, dht_cnt = 0;
    bit trig = 0, relay_on = 0;

    init();

    lcd_goto(0, 0);
    lcd_puts("SMART HOME V2   ");
    delay_ms(500);

    while (1) {
        /* -------- 1. 采集 -------- */
        ntc   = adc_pct(adc0808_read(0));   /* 热敏电阻（备用温度通道）        */
        gas   = adc_pct(adc0808_read(1));   /* 煤气                          */
        smoke = adc_pct(adc0808_read(2));   /* 烟雾                          */
        light = adc_pct(adc0808_read(3));   /* 光照：ADC0808 IN3              */

        if (++dht_cnt >= DHT_EVERY) {              /* 约 2s 读一次 DHT11            */
            dht_cnt = 0;
            dht_ok = dht11_read(&temp, &humi);
        }

        /* -------- 2. 按键：布防 / 撤防 -------- */
        if (KEY != key_last) {
            delay_ms(20);
            if (KEY != key_last) {
                key_last = KEY;
                if (key_last == 0) armed = !armed;
            }
        }

        /* -------- 3. 逻辑（带回差，避免临界抖动） -------- */
        if (gas > GAS_TH || smoke > SMK_TH) {
            trig = 1;                            /* 超过门限 -> 打开      */
        } else if (gas < GAS_TH - GAS_HYST && smoke < SMK_TH - GAS_HYST) {
            trig = 0;                            /* 跌到门限-回差 -> 关闭  */
        }
        fan_on = trig;                           /* 电机跟煤气/烟雾走     */
        alarm  = trig;
        if (armed) alarm = 1;                    /* 布防也触发报警        */

        /* 继电器同样带回差：30℃ 吸合，跌到 29℃ 才释放 */
        if (dht_ok && temp > TEMP_TH)                    relay_on = 1;
        else if (!dht_ok || temp < TEMP_TH - TEMP_HYST)  relay_on = 0;
        relay_set(relay_on);

        /* -------- 4. 显示 + 上报 -------- */
        show();
        if (++loop_cnt >= REPORT_EVERY) { loop_cnt = 0; uart_report(); }

        /* -------- 5. 输出 -------- */
        if (fan_on) step_run(4, 1);         /* 排风扇转 4 拍              */
        else        step_off();

        if (alarm) {
            LED = 1;
            beep(200);                      /* 约 130ms 鸣叫                */
            LED = 0;
            delay_ms(100);
        } else {
            LED = 0;
            BEEP = 0;
            delay_ms(LOOP_DELAY_MS);
        }
    }
}

