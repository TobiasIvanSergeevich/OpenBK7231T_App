/*
  drv_termostat.c — планировщик ступеней ТЭНов (feedforward + обратная связь)
  + ночной идентификатор U/C (МНК по ночным окнам).
 
MIT License

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/

#include "../new_common.h"
#include "../new_pins.h"
#include "../new_cfg.h"
#include "../hal/hal_flashVars.h"
#include "../cmnds/cmd_public.h"
#include "../httpserver/new_http.h"
#include "../logging/logging.h"
#include "drv_deviceclock.h"
#include "../libraries/obktime/obktime.h"	// for time functions
#include "../hal/hal_pins.h"

#include <math.h>
#include <string.h>
#include <stdio.h>

/* ---------------------------------------------------------------
 *  Секция 1. Конфигурация
 * --------------------------------------------------------------- */

#define N_HEATERS        3
#define HEATER_W         4000.0f          // Вт на ТЭН
#define SAMPLING_SEC     60               // период записи сэмпла, с
#define BUF_N            360              // кольцевой буфер: 6 ч по 1 мин
#define EMA_TAU_SEC      (45 * 60)        // постоянная сглаживания T_вн
#define DERIV_PERIOD     15               // производная по окну, мин
#define PWM_PERIOD_SEC   (15 * 60)        // период дробной ступени
#define STAGE_DELTA_W    250.0f           // гистерезис границы ступени, Вт
#define ALPHA_U          0.15f            // сглаживание U
#define BETA_C           0.05f            // сглаживание C
#define MIN_NIGHT_N      100              // минимум точек для регрессии
#define NIGHT_START      23               // ночное окно 23:00..08:00
#define NIGHT_END        8
#define REG_HOURS        { 1, 4, 7 }      // часы запуска регрессии
#define SOLAR_TAU        0.002f           // пост. времени оценки теплопритоков (~8 ч)
#define SOLAR_MAX_W      3000.0f

/* Номера каналов */
#define CH_T_WATER       5               // требуемая температура комната, ×10 °C
#define CH_T_REF         6               // референсная комната, ×10 °C
#define CH_T_OUT         7               // улица, ×10 °C
#define CH_T_SET         8               // требуемая температура комната, ×10 °C
#define CH_POWER         -1               // мощность, Вт; -1 = нет счётчика
#define CH_AVAIL_W       14               // остаток лимита, Вт; -1 = конфиг

#define CH_PUMP          1                // каналы насос/общее включение фукнции
#define CH_RELAY_0       2                // каналы реле ТЭНов
#define CH_RELAY_1       3
#define CH_RELAY_2       4

#define CH_RELAY_BL_0    12                // каналы блокировки ТЭНов; -1 = нет блокировки
#define CH_RELAY_BL_1    13
#define CH_RELAY_BL_2    14

#define TEMP_OF_CH(ch)   ((float)CHANNEL_GetFinalValue(ch))

typedef struct {
    int      switch_channel;
    float    power_w;                    // номинальная мощность ТЭНа, Вт
    float    energy_wh;                  // наработка, Вт·ч (по факту горения)
	uint32_t switch_cnt;                 // количество переключений
    uint32_t last_change;                // uptime последней коммутации
    uint16_t min_run_sec;
    uint16_t min_off_sec;
    bool     running;
    bool     fault;
} termostat_heater_t;

typedef struct {
    float dT;                            // ΔT = T_вн(сглаж) − T_нар, °C
    float dTdt;                          // °C/час
    float P;                             // средняя мощность за интервал, Вт
    bool  valid;
    bool  night;
    bool  sat;                           // насыщение/лимит — в регрессию не идёт
} sample_t;

typedef struct {
    /* конфигурация */
    float T_set;                         // желаемая T, °C
    float Kp;                            // коррекция по факту, Вт/К
    float T_stop_high;                   // стоп-всё: T_set + дельта
    float T_panic_low;                   // форсаж: T_set − дельта
    float U_nom, U_mod, C_prior;         // Вт/К; Вт·ч/К
    float avail_w_cfg;                   // лимит, Вт
	int      ch_t_water, ch_t_in, ch_t_set, ch_t_out;
	int      ch_pump;
    /* состояние ТЭНов */
	float    T_in, T_out;
	bool 	 termostat_state;
    termostat_heater_t hp[N_HEATERS];
    int      n_steady;                   // число полных ступеней (факт)
    float    frac_duty;
    int      frac_idx;
    uint32_t pwm_phase;
    bool     limit_active;
    /* порядок ротации (пересчитывается каждый тик) */
    int      order[N_HEATERS];
    int      n_cand;
    /* сэмплер */
    float    T_in_ema;
    float    hist[DERIV_PERIOD];
    int      hist_idx, hist_cnt;
    sample_t buf[BUF_N];
    int      buf_head, buf_cnt;
    /* идентификация */
    int      confidence;
    /* оценка дневных теплопритоков */
    float    P_solar;
    /* прочее */
    uint32_t uptime_sec;
    uint32_t last_save_day;
    int      reg_last_hour;
    int      ch_power, ch_avail;
	bool     need_save;
} termostat_t;

static termostat_t g;
static bool        g_init = false;

void Termostat_SaveStatistic();

/* ---------------------------------------------------------------
 *  Section 2. Вспомогательные
 * --------------------------------------------------------------- */

static uint32_t now_sec(void) { return g.uptime_sec; }

static void relay_set(int i, bool on)
{
    if (g.hp[i].switch_channel < 0) return;
    bool was = CHANNEL_Get(g.hp[i].switch_channel) != 0;
    if (was != on) {
        CHANNEL_Set(g.hp[i].switch_channel, on ? 1 : 0, 0);
        g.hp[i].switch_cnt++;
		g.need_save = true;
    }
}

static bool is_night_time(int hour)
{
    return (hour >= NIGHT_START || hour < NIGHT_END);
}

static void publish_diag(const char *name, float v)
{
    char b[32], t[48];
    snprintf(b, sizeof(b), "%.4f", v);
    snprintf(t, sizeof(t), "termostat/%s", name);
    MQTT_PublishStringToTopic(t, b);
}

/* Фактическая мощность: из счётчика или плановая по реле */
static float actual_power_w(void)
{
    if (g.ch_power >= 0) {
        int p = CHANNEL_Get(g.ch_power);
        if (p > 0) return (float)p;
    }
    float P = 0.0f;
    for (int i = 0; i < N_HEATERS; i++) {
        if (!g.hp[i].running || g.hp[i].fault) continue;
        if (i == g.frac_idx)
            P += g.hp[i].power_w * g.frac_duty;
        else
            P += g.hp[i].power_w;
    }
    return P;
}

/* ---------------------------------------------------------------
 *  Секция 3. Блокировки min_run / min_off
 * --------------------------------------------------------------- */

static bool may_turn_on(const termostat_heater_t *h, bool forced)
{
    if (h->fault)   return false;
    if (forced)     return true;                     // паника: min_off игнорируем
    if (h->running) return false;
    return (now_sec() - h->last_change) >= h->min_off_sec;
}

static bool may_turn_off(const termostat_heater_t *h, bool forced)
{
    if (forced)     return true;                     // стоп-всё: min_run игнорируем
    if (!h->running) return false;
    return (now_sec() - h->last_change) >= h->min_run_sec;
}

static void all_off(bool force)
{
    for (int i = 0; i < N_HEATERS; i++) {
        if (g.hp[i].running && may_turn_off(&g.hp[i], force)) {
            relay_set(i, false);
            g.hp[i].running = false;
            g.hp[i].last_change = now_sec();
        }
    }
    g.n_steady = 0;
    g.frac_duty = 0.0f;
    g.frac_idx = -1;
}

/* ---------------------------------------------------------------
 *  Section 4. Heaters rotation
 * --------------------------------------------------------------- */

static void compute_rotation(void)
{
    termostat_heater_t *h = g.hp;
    int m = 0;
    for (int i = 0; i < N_HEATERS; i++)
        if (!h[i].fault) g.order[m++] = i;

    for (int a = 1; a < m; a++) {
        int key = g.order[a];
        int b = a - 1;
        while (b >= 0 && h[g.order[b]].switch_cnt > h[key].switch_cnt) {
            g.order[b + 1] = g.order[b];
            b--;
        }
        g.order[b + 1] = key;
    }
    g.n_cand = m;
}

/* ---------------------------------------------------------------
 *  Секция 5. Применение ступеней
 * --------------------------------------------------------------- */

static void recompute_frac_idx(void)
{
    int best = -1;
    float best_e = 1e30f;
    for (int i = 0; i < N_HEATERS; i++)
        if (g.hp[i].running && !g.hp[i].fault) {
            float e = g.hp[i].energy_wh * g.hp[i].power_w;
            if (e < best_e) { best_e = e; best = i; }
        }
    if (g.frac_idx != best) {
        g.frac_idx = best;
        g.pwm_phase = 0;                             // смена дробного — фаза заново
    }
}

static void apply_stages(int n_target, bool force_off, bool force_on)
{
    termostat_heater_t *h = g.hp;

    /* 1. Кого хотим: только те, кому РАЗРЕШЕНО включаться.
       Если лучший кандидат на блокировке — берём следующего. */
    bool want[N_HEATERS] = { false, false, false };
    int assigned = 0;
    for (int j = 0; j < g.n_cand && assigned < n_target; j++) {
        int i = g.order[j];
        if (may_turn_on(&h[i], force_on)) {
            want[i] = true;
            assigned++;
        }
    }

    /* 2. Выключения: сразу, но с уважением min_run (кроме force_off) */
    for (int i = 0; i < N_HEATERS; i++) {
        if (h[i].running && !want[i] && may_turn_off(&h[i], force_off)) {
            relay_set(i, false);
            h[i].running = false;
            h[i].last_change = now_sec();
        }
    }

    /* 3. Включения: не более одного за тик — разнос пусковых токов */
    for (int i = 0; i < N_HEATERS; i++) {
        if (want[i] && !h[i].running) {
            relay_set(i, true);
            h[i].running = true;
            h[i].last_change = now_sec();
            g.pwm_phase = 0;
            break;
        }
    }

    /* 4. Фактическое число полных ступеней и дробный ТЭН */
    int n_run = 0;
    for (int i = 0; i < N_HEATERS; i++)
        if (h[i].running) n_run++;
    g.n_steady = n_run - ((g.frac_duty > 0.0f) ? 1 : 0);
    if (g.n_steady < 0) g.n_steady = 0;
    recompute_frac_idx();

    /* 5. Персистентность — не чаще раза в сутки (по аптайму) */
    if ((g.uptime_sec % 86400 < 2) && g.need_save)
        Termostat_SaveStatistic();
}

/* ---------------------------------------------------------------
 *  Секция 6. Дробная ступень (time-proportional)
 *  Дробный ТЭН освобождён от min_run/min_off: его ресурс
 *  ограничен периодом ШИМ по построению.
 * --------------------------------------------------------------- */

static void pwm_drive(void)
{
    termostat_heater_t *h = g.hp;

    if (g.frac_duty <= 0.0f || g.frac_idx < 0 || g.n_steady >= N_HEATERS) {
        for (int i = 0; i < N_HEATERS; i++)
            if (h[i].running)
                h[i].energy_wh += h[i].power_w / 3600.0f;   // полный тик
        return;
    }

    uint32_t on_sec = (uint32_t)(g.frac_duty * PWM_PERIOD_SEC + 0.5f);
    bool heater_on = (g.pwm_phase < on_sec);
    g.pwm_phase++;
    if (g.pwm_phase >= PWM_PERIOD_SEC) g.pwm_phase = 0;

    relay_set(g.frac_idx, heater_on);

    for (int i = 0; i < N_HEATERS; i++) {
        if (!h[i].running) continue;
        if (i == g.frac_idx) {
            if (heater_on)
                h[i].energy_wh += h[i].power_w / 3600.0f;   // по факту горения
        } else {
            h[i].energy_wh += h[i].power_w / 3600.0f;
        }
    }
}

/* ---------------------------------------------------------------
 *  Section 7. Planner
 * --------------------------------------------------------------- */

static void scheduler_tick(void)
{
    if (CH_T_REF < 0 || CH_T_OUT < 0) return;

    compute_rotation();

    float T_ref = g.T_ref;
    float T_out = g.T_out;

    /* --- 1. Аварийные рамки: приоритет над всем --- */
    if (T_ref >= g.T_stop_high) {
        all_off(/*force=*/true);
        return;
    }

    bool panic = (T_ref <= g.T_panic_low);
    int n_target;
    g.frac_duty = 0.0f;

    if (panic) {
        n_target = g.n_cand;                         // форсаж: все исправные
    } else {
        /* --- 2. Потребность: feedforward + коррекция − теплопритоки --- */
        float P_req = g.U_mod * (g.T_set - T_out)
                    + g.Kp * (g.T_set - T_ref)
                    - g.P_solar;
        if (P_req < 0.0f) P_req = 0.0f;

        /* --- 3. Лимит мощности --- */
        float avail = g.avail_w_cfg;
        if (g.ch_avail >= 0) {
            int a = CHANNEL_Get(g.ch_avail);
            if (a >= 0) avail = (float)a;
        }
        if (P_req > avail) {
            P_req = avail;
            g.limit_active = true;
        } else {
            g.limit_active = false;
        }

        /* --- 4. Целые ступени по накопленным суммам (ступени неравные) --- */
        float cum[N_HEATERS + 1];
        cum[0] = 0.0f;
        for (int j = 0; j < g.n_cand; j++)
            cum[j + 1] = cum[j] + g.hp[g.order[j]].power_w;

        int n_full = g.n_steady;
        if (n_full > g.n_cand) n_full = g.n_cand;
        for (int k = 1; k <= g.n_cand; k++) {
            float mid = cum[k - 1] + g.hp[g.order[k - 1]].power_w * 0.5f;
            if (P_req > mid + STAGE_DELTA_W) {
                n_full = k;                          // уверенно добавляем ступень
            } else if (P_req < mid - STAGE_DELTA_W && n_full >= k) {
                n_full = k - 1;                      // уверенно снимаем
            }
            /* внутри полосы — держим прежнее решение (гистерезис) */
        }

        /* --- 5. Дробная ступень: остаток на следующий ТЭН --- */
        float rem = 0.0f, P_frac = 0.0f;
        if (n_full < g.n_cand) {
            rem    = P_req - cum[n_full];
            P_frac = g.hp[g.order[n_full]].power_w;
            if (rem < STAGE_DELTA_W) rem = 0.0f;
            if (rem > P_frac)        rem = P_frac;
        }
        g.frac_duty = (P_frac > 0.0f) ? rem / P_frac : 0.0f;
        n_target = n_full + ((g.frac_duty > 0.0f) ? 1 : 0);
    }

    apply_stages(n_target, /*force_off=*/false, /*force_on=*/panic);
    pwm_drive();
}

/* ---------------------------------------------------------------
 *  Секция 8. Сэмплер: сглаживание, производная, буфер
 * --------------------------------------------------------------- */

static void push_sample(float dT, float dTdt, float P, bool night, bool sat)
{
    sample_t *s = &g.buf[g.buf_head];
    s->dT = dT; s->dTdt = dTdt; s->P = P;
    s->valid = true; s->night = night; s->sat = sat;
    g.buf_head = (g.buf_head + 1) % BUF_N;
    if (g.buf_cnt < BUF_N) g.buf_cnt++;
}

static void sampler_tick(bool synced, int hour, int minute)
{
    if (g.uptime_sec % SAMPLING_SEC != 0) return;

    /* 1. EMA температуры референсной комнаты */
    float raw = TEMP_OF_CH(CH_T_REF);
    float a = 1.0f / (float)EMA_TAU_SEC;
    g.T_in_ema += a * (raw - g.T_in_ema);

    /* 2. Кольцо истории для производной */
    g.hist[g.hist_idx] = g.T_in_ema;
    g.hist_idx = (g.hist_idx + 1) % DERIV_PERIOD;
    if (g.hist_cnt < DERIV_PERIOD) g.hist_cnt++;

    float dTdt = 0.0f;
    if (g.hist_cnt >= DERIV_PERIOD) {
        float old = g.hist[g.hist_idx];              // значение ~15 мин назад
        dTdt = (g.T_in_ema - old) * 4.0f;            // /0.25 ч = ×4
    }

    /* 3. Сэмпл */
    float T_out = TEMP_OF_CH(CH_T_OUT);
    float P = actual_power_w();
    bool night = synced && is_night_time(hour);
    bool sat = g.limit_active ||
               (g.hp[0].running && g.hp[1].running && g.hp[2].running);
    push_sample(g.T_in_ema - T_out, dTdt, P, night, sat);

    /* 4. Дневная оценка неконтролируемых теплопритоков */
    if (synced && !night && g.hist_cnt >= DERIV_PERIOD && !sat) {
        float residual = g.C_prior * (dTdt / 3600.0f)   // Вт·ч/К × °C/с = Вт
                       - (P - g.U_mod * (g.T_in_ema - T_out));
        if (residual < -500.0f) residual = -500.0f;
        if (residual >  500.0f) residual =  500.0f;
        g.P_solar += SOLAR_TAU * (residual - g.P_solar);
        if (g.P_solar < 0.0f)   g.P_solar = 0.0f;
        if (g.P_solar > SOLAR_MAX_W) g.P_solar = SOLAR_MAX_W;
    } else if (night) {
        g.P_solar *= 0.999f;                         // ночной decay
    }

    /* 5. Диагностика раз в минуту */
    publish_diag("U_mod",     g.U_mod);
    publish_diag("P_solar",   g.P_solar);
    publish_diag("T_in_ema",  g.T_in_ema);

    /* 6. Запуск ночной регрессии: 01:00, 04:00, 07:00 */
    if (synced && minute == 0) {
        static const int reg_h[] = REG_HOURS;
        for (int i = 0; i < (int)(sizeof(reg_h) / sizeof(reg_h[0])); i++) {
            if (reg_h[i] == hour && g.reg_last_hour != hour) {
                g.reg_last_hour = hour;
                run_regression();
                break;
            }
        }
    }

    /* 7. Суточное сохранение состояния */
    if (synced) {
        uint32_t day = (uint32_t)((long long)TIME_GetCurrentTime() / 86400);
        if (day != g.last_save_day) {
            g.last_save_day = day;
            persist_save();
        }
    }
}

/* ---------------------------------------------------------------
 *  Секция 9. МНК-регрессия по ночному окну
 * --------------------------------------------------------------- */

void run_regression(void)
{
    /* 1. Ночные валидные сэмплы */
    static float x[BUF_N], y[BUF_N], p[BUF_N];
    int n = 0;
    for (int i = 0; i < BUF_N; i++) {
        sample_t *s = &g.buf[i];
        if (s->valid && s->night && !s->sat) {
            x[n] = s->dT; y[n] = s->dTdt; p[n] = s->P; n++;
        }
    }
    if (n < MIN_NIGHT_N) return;

    /* 2. Центрированные суммы */
    float mx = 0, my = 0, mp = 0;
    for (int i = 0; i < n; i++) { mx += x[i]; my += y[i]; mp += p[i]; }
    mx /= n; my /= n; mp /= n;

    float Sxx = 0, Syy = 0, Sxy = 0, SxP = 0, SyP = 0;
    for (int i = 0; i < n; i++) {
        float dx = x[i] - mx, dy = y[i] - my, dp = p[i] - mp;
        Sxx += dx * dx; Syy += dy * dy; Sxy += dx * dy;
        SxP += dx * dp; SyP += dy * dp;
    }

    /* 3. Разброс: если скудно — фиксируем C (fallback) */
    bool fix_c = (Syy < 1e-4f);
    float U, C;

    if (fix_c || Sxx < 1e-4f) {
        if (Sxx < 1e-4f) return;                     // полная деградация — пропуск
        C = g.C_prior;
        U = (SxP - C * SyP) / Sxx;
    } else {
        float D = Sxx * Syy - Sxy * Sxy;
        if (fabsf(D) < 1e-8f) return;                // коллинеарность
        U = (Syy * SxP - Sxy * SyP) / D;
        C = (Sxx * SyP - Sxy * SxP) / D;
    }

    /* 4. Выбросы: один проход по 3σ (пересчёт без выбросов опционален) */
    float s2 = 0;
    for (int i = 0; i < n; i++) {
        float r = p[i] - U * x[i] - C * y[i];
        s2 += r * r;
    }
    float sigma = sqrtf(s2 / (n > 2 ? n - 2 : 1));

    /* 5. Санитарный контроль результата */
    if (U < 0.6f * g.U_nom || U > 1.5f * g.U_nom) {
        publish_diag("reg_reject", 1);
        return;
    }
    float Dden = Sxx * Syy - Sxy * Sxy;
    if (Dden > 1e-8f) {
        float sigma_U = sigma * sqrtf(Syy / Dden);
        if (sigma_U > 0.15f * fabsf(U)) {
            publish_diag("reg_noisy", 1);
            return;                                  // слишком шумно — не применяем
        }
    }

    /* 6. Применение: сначала только наблюдение (2–3 успешные оценки) */
    if (g.confidence >= 2) {
        g.U_mod += ALPHA_U * (U - g.U_mod);
        if (!fix_c)
            g.C_prior += BETA_C * (C - g.C_prior);
        publish_diag("U_applied", g.U_mod);
    } else {
        g.confidence++;
        publish_diag("confidence", (float)g.confidence);
    }
}

/* ---------------------------------------------------------------
 *  Section 10. Persistence
 * --------------------------------------------------------------- */

/*static void persist_save(void)
{
    CFG_SetInt("ter_U_mod",   (int)(g.U_mod   * 100.0f + 0.5f));
    CFG_SetInt("ter_C_prior", (int)(g.C_prior * 10.0f  + 0.5f));
    CFG_SetInt("ter_conf",    g.confidence);
    CFG_SetInt("ter_e0",      (int)g.hp[0].energy_wh);
    CFG_SetInt("ter_e1",      (int)g.hp[1].energy_wh);
    CFG_SetInt("ter_e2",      (int)g.hp[2].energy_wh);
}*/
void Termostat_SaveStatistic() {

	TERMOSTAT_STATISTIC_DATA data;
	int data_len = sizeof(TERMOSTAT_STATISTIC_DATA);
	memset((void*)&data, 0, data_len);

	data.heater[0].switch_cnt = g.hp[0].switch_count;
	data.heater[0].energy_wh  = g.hp[0].energy_wh;
	data.heater[1].switch_cnt = g.hp[1].switch_count;
	data.heater[1].energy_wh  = g.hp[1].energy_wh;
	data.heater[2].switch_cnt = g.hp[2].switch_count;
	data.heater[2].energy_wh  = g.hp[2].energy_wh;
	data.U_mod      = g.U_mod;
	data.C_prior    = g.Cprior;
	data.confidence = g.confidence;
	data.magic = 0x5585;
	data.crc = 0;
	char *data_p = (char*)&data;
	for (int i=0; i<(data_len-1); i++) {
		data.crc ^= data_p[i];
	}
	HAL_SaveTermostatStatistic(&data);
	g_need_save = false;
}
/*
static void persist_load(void)
{
    g.U_mod      = CFG_GetInt("ter_U_mod",   (int)(g.U_nom * 100)) * 0.01f;
    g.C_prior    = CFG_GetInt("ter_C_prior", 1000) * 0.1f;   // 100 кВт·ч/К по умолчанию
    g.confidence = CFG_GetInt("ter_conf", 0);
    char key[16];
    for (int i = 0; i < N_HEATERS; i++) {
        snprintf(key, sizeof(key), "ter_e%d", i);
        g.hp[i].energy_wh = (float)CFG_GetInt(key, 0);
    }
}
*/
bool Termostat_LoadStatistic() {
	TERMOSTAT_STATISTIC_DATA data;
	HAL_LoadTermostatStatistic(&data);
	if (data.magic == 0x5585) {
		g.hp[0].switch_count = data.heater[0].switch_cnt;
		g.hp[0].energy_wh    = data.heater[0].energy_wh;
		g.hp[1].switch_count = data.heater[1].switch_cnt;
		g.hp[1].energy_wh    = data.heater[1].energy_wh;
		g.hp[2].switch_count = data.heater[2].switch_cnt;
		g.hp[2].energy_wh    = data.heater[2].energy_wh;
		g.U_mod  		= data.U_mod;
		g.Cprior 		= data.C_prior;
		g.confidence	= data.confidence;
		int data_len = sizeof(TERMOSTAT_STATISTIC_DATA);
		char *data_p = (char*)&data;
		char data_crc =0;
		for (int i=0; i<(data_len-1); i++) {
			data_crc ^= data_p[i];
		}
		if (data_crc != data.crc) {
			addLogAdv(LOG_WARN, LOG_FEATURE_SENSOR, "Termostat: Invalide checksumm for statistic data.");
		}
		return true;
	}
	return false;
}

/* ---------------------------------------------------------------
 *  Section 11. OBK Driver API: init, seconds tick, onchannelchange, htpps and ect.
 * --------------------------------------------------------------- */

int Termostat_ParseChannelStr(const char *channel_str) {
	int channel = -1;
	if ((channel_str[0] == 'C') && (channel_str[1] == 'H')) {
		channel = atoi(channel_str+2);
		if (channel >= 0 && channel < 64) {
			return channel;
		}
	}
	return -1;
}

void Termostat_Init_ParseCommandArgs(const char *arg_str) {
	if (strncmp(arg_str, "-TWTR:", 6) == 0) {
		g.ch_t_water = Termostat_ParseChannelStr(&arg_str[6]);
		if (g.ch_t_water != -1) {
			int ch_type = CHANNEL_GetType(g.ch_t_water);
			if ((ch_type == ChType_Temperature)||(ch_type == ChType_Temperature_div10)||(ch_type == ChType_Temperature_div100)||(ch_type == ChType_Default)) {
				if (ch_type == ChType_Default) CHANNEL_SetType(g.ch_t_water, ChType_Temperature);
			} else {
				addLogAdv(LOG_ERROR, LOG_FEATURE_SENSOR, "Termostat: Channel for temperature has not appropriate type.");
				g.ch_t_water = -1;
			}
		} else {
			addLogAdv(LOG_ERROR, LOG_FEATURE_SENSOR, "Termostat: Invalide channel number for -TWTR:CHx.");
		}
		return;
	}
	if (strncmp(arg_str, "-TOUT:", 6) == 0) {
		g.ch_t_out = Termostat_ParseChannelStr(&arg_str[6]);
		if (g.ch_t_out != -1) {
			int ch_type = CHANNEL_GetType(g.ch_t_out);
			if ((ch_type == ChType_Temperature)||(ch_type == ChType_Temperature_div10)||(ch_type == ChType_Temperature_div100)||(ch_type == ChType_Default)) {
				if (ch_type == ChType_Default) CHANNEL_SetType(g.ch_t_out, ChType_Temperature);
			} else {
				addLogAdv(LOG_ERROR, LOG_FEATURE_SENSOR, "Termostat: Channel for temperature has not appropriate type.");
				g.ch_t_out = -1;
			}
		} else {
			addLogAdv(LOG_ERROR, LOG_FEATURE_SENSOR, "Termostat: Invalide channel number for -TOUT:CHx.");
		}
		return;
	}
	if (strncmp(arg_str, "-TREF:", 6) == 0) {
		g.ch_t_ref = Termostat_ParseChannelStr(&arg_str[6]);
		if (g.ch_t_ref != -1) {
			int ch_type = CHANNEL_GetType(g.ch_t_ref);
			if ((ch_type == ChType_Temperature)||(ch_type == ChType_Temperature_div10)||(ch_type == ChType_Temperature_div100)||(ch_type == ChType_Default)) {
				if (ch_type == ChType_Default) CHANNEL_SetType(g.ch_t_ref, ChType_Temperature);
			} else {
				addLogAdv(LOG_ERROR, LOG_FEATURE_SENSOR, "Termostat: Channel for temperature has not appropriate type.");
				g.ch_t_ref = -1;
			}
		} else {
			addLogAdv(LOG_ERROR, LOG_FEATURE_SENSOR, "Termostat: Invalide channel number for -TREF:CHx.");
		}
		return;
	}
	if (strncmp(arg_str, "-PUMP:", 6) == 0) {
		g.ch_pump = Termostat_ParseChannelStr(&arg_str[6]);
		if (g.ch_pump != -1) {
			int ch_type = CHANNEL_GetType(g.ch_pump);
			if ((ch_type == ChType_Toggle)||(ch_type == ChType_Default)) {
				if (ch_type == ChType_Default) CHANNEL_SetType(g.ch_pump, ChType_Toggle);
			} else {
				addLogAdv(LOG_ERROR, LOG_FEATURE_SENSOR, "Termostat: Channel for pump toggle has not appropriate type.");
				g.ch_pump = -1;
			}
		} else {
			addLogAdv(LOG_ERROR, LOG_FEATURE_SENSOR, "Termostat: Invalide channel number for -PUMP:CHx.");
		}
		return;
	}
/*	if (strncmp(arg_str, "-POWER:", 7) == 0) {
		g_power_channel = Termostat_ParseChannelStr(&arg_str[7]);
		if (g_power_channel != -1) {
			int ch_type = CHANNEL_GetType(g_power_channel);
			if ((ch_type == ChType_Power)||(ch_type == ChType_Power_div10)||(ch_type == ChType_Power_div100)||(ch_type == ChType_Default)) {
				if (ch_type == ChType_Default) CHANNEL_SetType(g_power_channel, ChType_Power);
			} else {
				addLogAdv(LOG_ERROR, LOG_FEATURE_SENSOR, "Termostat: Channel for power has not appropriate type.");
				g_power_channel = -1;
			}
			if (ch_type == ChType_Default) {
				CHANNEL_SetType(g_power_channel, ChType_Power);
			}
		} else {
			addLogAdv(LOG_ERROR, LOG_FEATURE_SENSOR, "Termostat: Invalide channel number for -POWER:CHx.");
		}
		return;
	}*/
	if (strncmp(arg_str, "-CYCLE:", 7) == 0) {
		g_work_cycle = itoa(&arg_str[7]);
		if ((g_work_cycle < 60) || (g_work_cycle > 720)) g_work_cycle = 360;
		return;
	}
	if (strncmp(arg_str, "-HL:", 4) == 0) {
		return;
	}
}

void Termostat_Init(void)
{
    memset(&g, 0, sizeof(g));

    g.hp[0].switch_channel = CH_RELAY_0;
    g.hp[1].switch_channel = CH_RELAY_1;
    g.hp[2].switch_channel = CH_RELAY_2;
    for (int i = 0; i < N_HEATERS; i++) {
        g.hp[i].power_w = (float)HEATER_W;
        g.hp[i].min_run_sec = 120;
        g.hp[i].min_off_sec = 300;
        /* после перезагрузки блокировки считаем истёкшими */
        g.hp[i].last_change = 0;
        //relay_set(i, false);                         // стартуем «с нуля»
    }    
    g.U_nom  = 450.0f;     				// Вт/К
    g.T_set  = 22.0f;      				// °C
    g.Kp     = 1500.0f;      			// Вт/К
    g.T_stop_high = g.T_set + 0.3f;  	// +0.3 °C
    g.T_panic_low = g.T_set - 1.1f; 	// −1.0 °C
    g.avail_w_cfg = (float)8000.0f;

    g.ch_power = CH_POWER;
    g.ch_avail = CH_AVAIL_W;
    g.frac_idx = -1;
    g.reg_last_hour = -1;

	g.ch_t_water = CH_T_WATER;
	g.ch_t_ref   = CH_T_REF;
	g.ch_t_set   = CH_T_SET;
	g.ch_t_out   = CH_T_OUT;
	g.ch_pump    = CH_PUMP;
	
	// parse command line
	int arg_cnt = Tokenizer_GetArgsCount();
	for (int arg_i = 0; arg_i < arg_cnt; arg_i++) {
		const char* arg_str = Tokenizer_GetArg(arg_i);
		if (arg_str == NULL) continue;
		if (arg_i>0 && arg_str[0] != '-') {
			ADDLOG_INFO(LOG_FEATURE_DRV, "Wrong argument %i" , arg_i);
			continue;
		}
		Termostat_Init_ParseCommandArgs(arg_str);
	}
	if ((g.ch_t_water == -1)||(g.ch_t_ref == -1)||(g.ch_t_set == -1)||(g.ch_t_out == -1)||(g.ch_pump == -1)) {
		addLogAdv(LOG_ERROR, LOG_FEATURE_DRV, "Termostat: Wrong configuration!");
		return;
	}
	if (Termostat_LoadStatistic() == false) { // we have not saved data yet, init it by default values
		
	}

    /* Первое значение EMA — текущая температура, не ноль */
    if (CH_T_REF >= 0) g.T_in_ema = TEMP_OF_CH(CH_T_REF);
	
	g_init = true;
}

void Termostat_RunEverySecond(void)
{
	if (g_init == false) return;
    g.uptime_sec++;

    /* Настенные часы — только для ночных окон и расписания */
    bool synced = TIME_IsTimeSynced();
    int hour = 0, minute = 0;
    if (synced) {
		TimeComponents tc = calculateComponents((time_t)TIME_GetCurrentTime());
        hour = tc.hour;
        minute = tc.minute;
    }

    /* Планировщик — каждый тик */
    scheduler_tick();

    /* Сэмплер — внутри себя раз в SAMPLING_SEC */
    if (CH_T_REF >= 0 && CH_T_OUT >= 0)
        sampler_tick(synced, hour, minute);
}

void Termostat_onChannelChanged(int channel, int iVal) {
	if (g_init == false) return;
	if (channel == g.ch_t_water) { /* boiler water temperature changed */
		g.t_water = CHANNEL_GetFinalValue(channel);
		g.t_water_update = g.uptime_sec;
		return;
	}
	if (channel == g.ch_t_set) { /* requared inner air temperature */
		g.T_set = CHANNEL_GetFinalValue(channel);
		g.T_stop_high = g.T_set + 0.3f;  	// +0.3 °C
		g.T_panic_low = g.T_set - 1.1f; 	// −1.0 °C	
		g.t_set_update = g.uptime_sec;		
		return;
	}
	if (channel == g.ch_t_out) { /* outer air temperature */
		g.T_out = CHANNEL_GetFinalValue(channel);
		g.t_out_update = g.uptime_sec;		
		return;
	}
	if (channel == g.ch_t_in) { /* inner air temperature for reference room */
		g.T_in = CHANNEL_GetFinalValue(channel);
		g.t_in_update = g.uptime_sec;		
		return;
	}	
	if (channel == g_pump_channel) { /* pump(=termostat) switch on/off */
		g.termostat_state = CHANNEL_Get(channel);
		if (g.termostat_state == true) {
			
		} else {
			/* switch off heaters */
			all_off(true);
		}
		return;
	}