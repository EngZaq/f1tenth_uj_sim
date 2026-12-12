/* Fast closed-loop lap simulation: the car's Pure Pursuit (our copy) driving a racing line on a kinematic car with
 * the measured actuation delay. C port of closed_loop_check.run() (same equations, same order), used as the fitness
 * of the delay-aware GA. Built and loaded by cl_fast.py (gcc -O3 -shared -fPIC).
 *
 * Controller (20 Hz): nearest point in a 60-point forward window; XTE / heading error; optional steer_delay_s
 * projection of the pose; Ld = clamp(0.3 + 0.5 v, 0.6, 1.6); steer = atan2(2 L sin(alpha), d) clamped left / right;
 * speed target = planned profile at the nearest point. Commands pass through a FIFO of delay_ticks controller ticks.
 * Plant (dt): steering first-order lag tau_s; speed first-order lag tau_v limited by a_accel and the braking fit
 * b0 + b1 v; kinematic bicycle at the rear axle.
 * Stop rule (the car's): |XTE| > xte_stop or |heading error| > herr_stop -> the car's PP stops publishing; here the
 * run ends with stopped = 1 (the car would halt).
 */
#include <math.h>

static double wrap(double a) {
    a = fmod(a + M_PI, 2.0 * M_PI);
    if (a < 0) a += 2.0 * M_PI;
    return a - M_PI;
}

/* bilinear EDT lookup, same convention as scipy map_coordinates(order=1, mode='nearest') in track.GridMap.clear */
static double clear_at(const double *edt, int h, int w, double res, double ox, double oy, double x, double y) {
    double col = (x - ox) / res - 0.5;
    double row = (h - 1) - ((y - oy) / res - 0.5);
    if (col < 0) col = 0;
    if (col > w - 1) col = w - 1;
    if (row < 0) row = 0;
    if (row > h - 1) row = h - 1;
    int c0 = (int)floor(col), r0 = (int)floor(row);
    int c1 = c0 + 1 < w ? c0 + 1 : c0, r1 = r0 + 1 < h ? r0 + 1 : r0;
    double fc = col - c0, fr = row - r0;
    double a = edt[r0 * w + c0] * (1 - fc) + edt[r0 * w + c1] * fc;
    double b = edt[r1 * w + c0] * (1 - fc) + edt[r1 * w + c1] * fc;
    return a * (1 - fr) + b * fr;
}

/* out[0] flying-lap mean (s, NAN if < 2 laps), out[1] laps done, out[2] max |xte|, out[3] rms xte,
 * out[4] max |heading err| deg, out[5] min clearance, out[6] max speed, out[7] stopped (0/1), out[8] sim time,
 * out[9] first lap time */
void cl_run(int n, const double *X, const double *Y, const double *YAW, const double *SEG, const double *PROF,
            double L_line, const double *edt, int h, int w, double res, double ox, double oy,
            double wheelbase, double steer_l, double steer_r, int laps, int delay_ticks, double steer_tau,
            double speed_tau, double comp_delay, double dt, double dt_ctrl, double a_accel, double b0, double b1,
            double xte_stop, double herr_stop_deg, int stop_on_fail, double *out) {
    double x = X[0], y = Y[0], th = YAW[0];
    double v = 0, delta = 0, cmd_v = 0, cmd_d = 0;
    double q[64];
    int qn = delay_ticks < 64 ? delay_ticks : 63, qh = 0;
    for (int i = 0; i < 64; i++) q[i] = 0;
    int idx = 0, nlap = 0;
    double t = 0, last_cross = 0, lapt[64];
    double xmax = 0, xsq = 0, hmax = 0, cmin = 1e9, vmax = 0;
    long nt = 0;
    int stopped = 0;
    int nsub = (int)lround(dt_ctrl / dt);
    double T_max = laps * L_line / 0.3 + 10;
    while (nlap < laps && t < T_max) {
        int k = idx;
        double best = 1e18;
        for (int j = 0; j < 60; j++) {
            int i = (idx + j) % n;
            double d = (X[i] - x) * (X[i] - x) + (Y[i] - y) * (Y[i] - y);
            if (d < best) { best = d; k = i; }
        }
        if (k < idx && idx - k > n / 2) {
            if (nlap < 64) lapt[nlap] = t - last_cross;
            nlap++;
            last_cross = t;
        }
        idx = k;
        double nx = -sin(YAW[k]), ny = cos(YAW[k]);
        double xte = (x - X[k]) * nx + (y - Y[k]) * ny;
        double herr = wrap(th - YAW[k]);
        double px = x, py = y, pth = th;
        int kk = k;
        if (comp_delay > 0 && v > 0) {
            double kap = tan(cmd_d) / wheelbase, ds = v * comp_delay;
            if (fabs(kap) < 1e-6) { px = x + ds * cos(th); py = y + ds * sin(th); }
            else {
                pth = th + kap * ds;
                px = x + (sin(pth) - sin(th)) / kap;
                py = y - (cos(pth) - cos(th)) / kap;
            }
            best = 1e18;
            for (int j = 0; j < 60; j++) {
                int i = (k + j) % n;
                double d = (X[i] - px) * (X[i] - px) + (Y[i] - py) * (Y[i] - py);
                if (d < best) { best = d; kk = i; }
            }
        }
        double Ld = 0.3 + 0.5 * v;
        if (Ld < 0.6) Ld = 0.6;
        if (Ld > 1.6) Ld = 1.6;
        int j = kk;
        double acc = 0;
        while (acc < Ld) { acc += SEG[j]; j = (j + 1) % n; }
        double dx = X[j] - px, dy = Y[j] - py, c = cos(pth), s = sin(pth);
        double lx = c * dx + s * dy, ly = -s * dx + c * dy;
        cmd_d = atan2(2 * wheelbase * sin(atan2(ly, lx)), hypot(lx, ly));
        if (cmd_d > steer_l) cmd_d = steer_l;
        if (cmd_d < -steer_r) cmd_d = -steer_r;
        cmd_v = PROF[k];
        if (fabs(xte) > xte_stop || fabs(herr) * 180.0 / M_PI > herr_stop_deg) {
            stopped = 1;
            if (stop_on_fail) break;
        }
        double d_in;
        if (qn == 0) d_in = cmd_d;
        else { d_in = q[qh]; q[qh] = cmd_d; qh = (qh + 1) % qn; }
        for (int i = 0; i < nsub; i++) {
            delta += (d_in - delta) * dt / steer_tau;
            double dv = (cmd_v - v) * dt / speed_tau;
            if (dv > 0) { if (dv > a_accel * dt) dv = a_accel * dt; }
            else { double lim = -(b0 + b1 * v) * dt; if (dv < lim) dv = lim; }
            v += dv;
            if (v < 0) v = 0;
            x += v * cos(th) * dt;
            y += v * sin(th) * dt;
            th = wrap(th + v * tan(delta) / wheelbase * dt);
            t += dt;
        }
        double fx = x + 0.305 * cos(th), fy = y + 0.305 * sin(th);
        double c1 = clear_at(edt, h, w, res, ox, oy, x, y), c2 = clear_at(edt, h, w, res, ox, oy, fx, fy);
        double cl = c1 < c2 ? c1 : c2;
        if (cl < cmin) cmin = cl;
        double ax = fabs(xte);
        if (ax > xmax) xmax = ax;
        xsq += xte * xte;
        nt++;
        double ah = fabs(herr) * 180.0 / M_PI;
        if (ah > hmax) hmax = ah;
        if (v > vmax) vmax = v;
    }
    double fly = NAN;
    if (nlap >= 2) {
        double sum = 0;
        int m = nlap < 64 ? nlap : 64;
        for (int i = 1; i < m; i++) sum += lapt[i];
        fly = sum / (m - 1);
    } else if (nlap == 1) fly = lapt[0];
    out[0] = fly; out[1] = nlap; out[2] = xmax; out[3] = nt ? sqrt(xsq / nt) : 0; out[4] = hmax;
    out[5] = cmin; out[6] = vmax; out[7] = stopped; out[8] = t; out[9] = nlap ? lapt[0] : NAN;
}
