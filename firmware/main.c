#include <reg52.h>

/* --- L293D Enable Pins (P1.0-P1.3 = Dir, P1.4-P1.5 = EN) --- */
sbit LEFT_EN    = P1^4;
sbit RIGHT_EN   = P1^5;

/* --- NEO-7M GPS TX -> P3.2 (INT0) --- */
sbit GPS_RX_PIN = P3^2;

/* --- Onboard LED (Active LOW) --- */
sbit USER_LED   = P2^0;

/* --- 10-Step 100 Hz PWM Presets (1 ms Timer 2 Tick) --- */
#define SPD_CREEP       5       /* 50% duty */
#define SPD_MED         7       /* 70% duty */
#define SPD_OVER       10       /* 100% duty */
#define SPD_TURN        6       /* 60% duty */
#define TURN_T         10       /* 10 * 10 ms = 0.1 s L/R turn pulse */

/* --- Geofencing, Watchdog & Speed Settings (1 unit = 0.001 min ~ 1.85 m) --- */
#define BREACH_N        2       /* 2 consecutive outside fixes to stop */
#define CTR_HALF_U      7       /* +/-7 units (~26 m box) */
#define FIX_TOUT_T     30       /* 30 * 100 ms = 3.0 s GPS loss timeout */
#define PR_PER_T       25       /* 25 * 100 ms = 2.5 s auto-print */
#define OV_RUN_T       14       /* 14 * 100 ms = 1.4 s Mode-3 burst */
#define MAX_KT          3       /* 3 knots (~5.5 km/h) live GPS limit */

/* --- 9600 Baud Software UART @ 11.0592 MHz --- */
#define SW_RELOAD    0xA0       /* Exact 96 cycles = 104.17 us */
#define SW_START     0x90       /* Centered ~1.5 bits minus ISR latency */

/* --- 64-Byte GPS RX Ring Buffer (IDATA) --- */
unsigned char idata gps_q[64];

/* --- Core State (DATA, auto-zeroed by startup) --- */
volatile unsigned char q_head, q_tail, sw_bit, sw_reg;
volatile unsigned char pwm_tk, t10, act_duty, sel_duty, moving;
volatile unsigned char pr_t, fix_t, ov_t, turn_t;

/* f_box: [0]=min_lat, [1]=max_lat, [2]=min_lon, [3]=max_lon */
unsigned int  f_box[4], c1_lat, c1_lon, curr_lat, curr_lon;
unsigned char rmc_cnt, out_cnt;

/* --- Streaming NMEA Parser State --- */
unsigned char p_st, p_xor, p_chk, p_fld, p_idx, p_m, p_fc, p_spd;
unsigned int  p_val, p_lat, p_lon;

/* --- Bit Flags --- */
volatile bit fix_ok, fix_rst, fence_ok, gps_lost, lost_due, ov_arm, ov_due, pr_due, turn_due;
bit c1_ok, breach, ov_flag, p_rmc, p_vld, p_dot;

const unsigned int  code p10[5]     = { 10000, 1000, 100, 10, 1 };
const unsigned char code dir_ch[4]  = { 'F', 'B', 'L', 'R' };
const unsigned char code dir_p1[4]  = { 0xC5, 0xCA, 0xC6, 0xC9 };
const unsigned char code spd_tbl[3] = { SPD_CREEP, SPD_MED, SPD_OVER };

/* --- Prototypes --- */
void TxC(char ch);
void TxS(char code *s);
void TxLn(char code *s);
void TxCoord(unsigned int v);
void Print_Box(void);
void Print_GPS(void);
void Motor_Stop(void);
void Clr_Faults(void);
void Apply_RMC(void);
void Feed_GPS(unsigned char c);
void Process_Cmd(char c);

void main(void) {
    char c;

    sel_duty = SPD_CREEP;
    fix_t    = FIX_TOUT_T;
    Motor_Stop();
    USER_LED = 1;

    /* Timer 1: 9600 Baud Hardware UART | Timer 0: Mode 2 SwUART */
    TMOD = 0x22;
    TH1  = 0xFD;
    TL1  = 0xFD;
    SCON = 0x50;
    TR1  = 1;

    /* High-Priority INT0 + Timer 0 for GPS RX on P3.2 */
    TH0 = SW_RELOAD;
    TL0 = SW_RELOAD;
    IT0 = 1;
    PX0 = 1;
    PT0 = 1;
    EX0 = 1;

    /* Timer 2: 1 ms Low-Priority PWM & 100 ms Sub-Tick Watchdog */
    RCAP2H = 0xFC;
    RCAP2L = 0x66;
    TH2    = 0xFC;
    TL2    = 0x66;
    ET2    = 1;
    TR2    = 1;

    EA = 1;
    TxLn("OK");

    while (1) {
        if (RI) {
            c  = SBUF;
            RI = 0;
            Process_Cmd(c);
        }

        while (q_tail != q_head) {
            Feed_GPS(gps_q[q_tail]);
            q_tail = (q_tail + 1) & 0x3F;
        }

        if (turn_due) {
            turn_due = 0;
            Motor_Stop();
        }

        if (lost_due) {
            lost_due = 0;
            Motor_Stop();
            TxLn("GPS_LOST");
        }

        if (ov_due) {
            ov_due  = 0;
            Motor_Stop();
            ov_flag = 1;
            TxS("MAX 6.");
            TxC('2' + (rmc_cnt & 3));
            TxLn(" STOP");
        }

        if (pr_due) {
            pr_due = 0;
            Print_GPS();
        }
    }
}

/* --- INT0 ISR (Bank 1): GPS Start Bit --- */
void Ext0_ISR(void) interrupt 0 using 1 {
    EX0    = 0;
    sw_bit = 0;
    sw_reg = 0;
    TL0    = SW_START;
    TF0    = 0;
    ET0    = 1;
    TR0    = 1;
}

/* --- Timer 0 ISR (Bank 1): 9600-Baud GPS Bit Sampler --- */
void T0_ISR(void) interrupt 1 using 1 {
    if (sw_bit < 8) {
        sw_reg >>= 1;
        if (GPS_RX_PIN) sw_reg |= 0x80;
        sw_bit++;
    } else {
        TR0 = 0; ET0 = 0; IE0 = 0; EX0 = 1;
        if (GPS_RX_PIN) {
            gps_q[q_head] = sw_reg;
            q_head = (q_head + 1) & 0x3F;
        }
    }
}

/* --- Timer 2 ISR (Bank 2): 1 ms PWM + 10 ms Turn Pulse + 100 ms Watchdog --- */
void T2_ISR(void) interrupt 5 using 2 {
    TF2 = 0;

    if (++pwm_tk >= 10) {
        pwm_tk = 0;

        if (moving == 2 && !--turn_t) {
            moving   = 0;
            turn_due = 1;
        }

        if (++t10 >= 10) {
            t10 = 0;

            if (fix_rst) {
                fix_rst = 0;
                fix_t   = 0;
            } else if (fix_t < FIX_TOUT_T) {
                fix_t++;
            }

            if (fix_t >= FIX_TOUT_T) {
                fix_ok = 0;
                if (fence_ok && !gps_lost) {
                    gps_lost = 1;
                    lost_due = 1;
                    moving   = 0;
                    ov_arm   = 0;
                }
            }

            if (++pr_t >= PR_PER_T) {
                pr_t   = 0;
                pr_due = 1;
            }

            if (ov_arm && moving == 1 && ++ov_t >= OV_RUN_T) {
                ov_arm = 0;
                moving = 0;
                ov_due = 1;
            }

            if (ov_flag || breach || gps_lost) {
                USER_LED = !USER_LED;
            }
        }
    }

    if (moving && pwm_tk < act_duty) {
        LEFT_EN  = 1;
        RIGHT_EN = 1;
    } else {
        LEFT_EN  = 0;
        RIGHT_EN = 0;
    }
}

/* --- Compact Serial Helpers --- */
void TxC(char ch) {
    SBUF = ch;
    while (!TI);
    TI = 0;
}

void TxS(char code *s) {
    while (*s) TxC(*s++);
}

void TxLn(char code *s) {
    TxS(s);
    TxC('\r');
    TxC('\n');
}

void TxCoord(unsigned int v) {
    unsigned char i, d;
    for (i = 0; i < 5; i++) {
        if (i == 2) TxC('.');
        d = '0';
        while (v >= p10[i]) {
            v -= p10[i];
            d++;
        }
        TxC(d);
    }
}

void Print_Box(void) {
    unsigned char i;
    TxS("B ");
    for (i = 0; i < 4; i++) {
        TxCoord(f_box[i]);
        TxC(' ');
    }
    TxLn("");
}

void Print_GPS(void) {
    if (!fix_ok) {
        TxS("NF ");
        TxC('0' + (rmc_cnt / 100));
        TxC('0' + ((rmc_cnt / 10) % 10));
        TxC('0' + (rmc_cnt % 10));
        TxLn("");
        return;
    }
    TxS("G ");
    TxCoord(curr_lat);
    TxC(',');
    TxCoord(curr_lon);
    TxC(' ');
    if (!fence_ok) TxLn("OFF");
    else           TxLn(breach ? "OUT" : "IN");
}

/* --- Streaming Checksum-Verified $GPRMC / $GNRMC Parser --- */
void Feed_GPS(unsigned char c) {
    unsigned char d;
    unsigned int  t;

    if (c == '$') {
        p_st = 1; p_xor = 0; p_fld = 0; p_idx = 0;
        p_rmc = 1; p_vld = 0; p_spd = 0;
        return;
    }

    if (p_st == 1) {
        if (c == '*') { p_st = 2; return; }
        p_xor ^= c;

        if (c == ',') {
            if (p_fld == 3)      p_lat = p_val;
            else if (p_fld == 5) p_lon = p_val;
            p_fld++; p_idx = 0; p_m = 0; p_fc = 0; p_dot = 0; p_val = 0;
            return;
        }

        if (!p_rmc) return;

        if (!p_fld) {
            if ((p_idx == 3 && c != 'M') || (p_idx == 4 && c != 'C')) p_rmc = 0;
            p_idx++;
        } else if (p_fld == 2) {
            if (!p_idx) p_vld = (c == 'A');
            p_idx++;
        } else if (p_fld == 3 || p_fld == 5) {
            if (c == '.') {
                p_dot = 1;
                p_val = p_m;
            } else {
                d = c - '0';
                if (!p_dot) {
                    p_m = (p_m % 10) * 10 + d;
                } else if (p_fc < 3) {
                    t     = p_val << 1;
                    p_val = (t << 2) + t + d;
                    p_fc++;
                }
            }
        } else if (p_fld == 7) {
            if (c == '.') {
                p_dot = 1;
            } else if (!p_dot) {
                d = c - '0';
                if (p_spd < 25) p_spd = p_spd * 10 + d;
            }
        }
    } else if (p_st) {
        if (c <= '9') d = c - '0';
        else          d = c - 55;

        if (p_st == 2) {
            p_chk = d << 4;
            p_st  = 3;
        } else {
            p_st = 0;
            if ((p_chk | d) == p_xor && p_rmc) Apply_RMC();
        }
    }
}

/* --- Apply Checksum-Verified RMC Fix --- */
void Apply_RMC(void) {
    rmc_cnt++;
    if (!p_vld) { fix_ok = 0; return; }

    fix_rst  = 1;
    fix_ok   = 1;
    curr_lat = p_lat;
    curr_lon = p_lon;

    if (gps_lost) {
        gps_lost = 0;
        if (!ov_flag && !breach) USER_LED = 1;
        TxLn("GPS_OK");
    }

    if (p_spd >= MAX_KT && !ov_flag) {
        Motor_Stop();
        ov_flag = 1;
        TxLn("SPD STOP");
    }

    if (fence_ok) {
        if (curr_lat < f_box[0] || curr_lat > f_box[1] ||
            curr_lon < f_box[2] || curr_lon > f_box[3]) {
            if (out_cnt < BREACH_N) out_cnt++;
            if (out_cnt >= BREACH_N && !breach) {
                breach = 1;
                Motor_Stop();
                TxLn("FENCE STOP");
            }
        } else {
            out_cnt = 0;
            if (breach) {
                breach   = 0;
                USER_LED = 1;
                TxLn("IN");
            }
        }
    }
}

void Motor_Stop(void) {
    moving   = 0;
    act_duty = 0;
    ov_arm   = 0;
    turn_due = 0;
    P1       = 0xC0;
    if (!ov_flag && !breach && !gps_lost) USER_LED = 1;
}

void Clr_Faults(void) {
    Motor_Stop();
    breach   = 0;
    gps_lost = 0;
    lost_due = 0;
    out_cnt  = 0;
}

void Process_Cmd(char c) {
    unsigned char i;
    unsigned int  t;

    if (c >= 'a') c -= 32;

    if (fence_ok && (c == 'F' || c == 'B') && (gps_lost || breach)) {
        Motor_Stop();
        TxLn("BLK");
        return;
    }

    for (i = 0; i < 4; i++) {
        if (c == dir_ch[i]) {
            moving   = 0;
            turn_due = 0;
            turn_t   = TURN_T;
            ov_flag  = 0;
            ov_arm   = 0;
            P1       = dir_p1[i];
            act_duty = (i < 2) ? sel_duty : SPD_TURN;
            moving   = (i < 2) ? 1 : 2;
            USER_LED = 0;
            if (!i && sel_duty == SPD_OVER) { ov_t = 0; ov_arm = 1; }
            TxC(c); TxLn("");
            return;
        }
    }

    if (c >= '1' && c <= '3') {
        sel_duty = spd_tbl[c - '1'];
        ov_flag  = 0;
        ov_arm   = 0;
        if (moving == 1) {
            act_duty = sel_duty;
            if (c == '3') { ov_t = 0; ov_arm = 1; }
        }
        TxC(c); TxLn("");
    } else if (c == 'S') {
        ov_flag = 0;
        Motor_Stop();
        TxLn("S");
    } else if (c == '0') {
        fence_ok = 0;
        c1_ok    = 0;
        Clr_Faults();
        TxLn("CLR");
    } else if (c == 'A') {
        if (!fix_ok) { TxLn("ERR"); return; }
        fence_ok = 0;
        Clr_Faults();
        c1_lat = curr_lat;
        c1_lon = curr_lon;
        c1_ok  = 1;
        TxLn("C1");
    } else if (c == 'Z') {
        if (!fix_ok || !c1_ok) { TxLn("ERR"); return; }
        Clr_Faults();
        t = curr_lat;
        if (c1_lat > t) { f_box[0] = t; f_box[1] = c1_lat; }
        else            { f_box[0] = c1_lat; f_box[1] = t; }
        t = curr_lon;
        if (c1_lon > t) { f_box[2] = t; f_box[3] = c1_lon; }
        else            { f_box[2] = c1_lon; f_box[3] = t; }
        c1_ok    = 0;
        fence_ok = 1;
        Print_Box();
    } else if (c == 'C') {
        if (!fix_ok) { TxLn("ERR"); return; }
        Clr_Faults();
        c1_ok    = 0;
        f_box[0] = curr_lat - CTR_HALF_U;
        f_box[1] = curr_lat + CTR_HALF_U;
        f_box[2] = curr_lon - CTR_HALF_U;
        f_box[3] = curr_lon + CTR_HALF_U;
        fence_ok = 1;
        Print_Box();
    } else if (c == 'P') {
        Print_GPS();
    }
}
