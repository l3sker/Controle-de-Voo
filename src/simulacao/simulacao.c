#include <math.h>
#include "config.h"
#include "planta.h"
#include "controlador.h"
#include "simulacao.h"

#define LIMITE (60.0 * GRAUS_RADIANOS)              /* acima disso, instável */

double perturbacao(const Cenario *c, double t){
    if (t < c->pert_t_ini) return 0.0;
    if (t > c->pert_t_fim) t = c->pert_t_fim; 

    double tau = c->pert_b + c->pert_a * (t - c->pert_t_ini);

    if (tau > c->pert_max) tau = c->pert_max;
    if (tau < c->pert_min) tau = c->pert_min;
    return tau;
}

int simula(const Cenario *c, const Ganhos *g, FILE *csv, Metricas *m){
    if (c == NULL || g == NULL || m == NULL)                                                           return SIM_ERRO_PARAM;
    if (!(c->t_total > 0.0) || !(g->kp >= 0.0) || !(g->ki >= 0.0) || !(g->kd >= 0.0))                  return SIM_ERRO_PARAM;
    if (!(c->pert_min <= c->pert_max) || !(c->pert_t_fim >= c->pert_t_ini) || !(c->pert_t_ini >= 0.0)) return SIM_ERRO_PARAM;
    
    double desejado = c->desejado * GRAUS_RADIANOS;
    int n_passos = (int)(c->t_total / DT);
    double ang_est, vel_corrigida, delta;
    Leitura leitura;
    FiltroComp filtro;
    Pid pid;
    Planta p;

    m->itae = 0.0;
    m->pico = 0.0;
    m->iae = 0.0;
    m->instavel = 0;

    sensores_inicia();
    planta_inicia(&p, c->ang_inicial);
    filtro_inicia(&filtro, ALFA, p.ang_inclinacao);
    pid_inicia(&pid, g->kp, g->ki, g->kd);

    if (csv != NULL)    fprintf(csv, "tempo,angulo_real,angulo_estimado,desejado,delta,perturbacao\n");

    for (int i = 0; i < n_passos; i++) {
        double t = i * DT;
        double tau = perturbacao(c, t);

        /* sensores -> filtro -> PID */
        sensor_ler(&leitura, &p);     
        if (filtro_atualiza(&filtro, &leitura, DT, &ang_est, &vel_corrigida) != FILTRO_OK) return SIM_ERRO_PARAM;
        if (pid_calcula(&pid, desejado, ang_est, vel_corrigida, DT, &delta) != PID_OK)     return SIM_ERRO_PARAM;

        double erro = fabs(desejado - p.ang_inclinacao);
        m->itae += t * erro * DT;
        m->iae += erro * DT;
        if (erro > m->pico) m->pico = erro;
        /* CSV */
        if (csv != NULL)    fprintf(csv, "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",t, p.ang_inclinacao / GRAUS_RADIANOS, ang_est / GRAUS_RADIANOS, c->desejado, delta, tau);

        planta_passo(&p, tau, delta);

        if (p.ang_inclinacao != p.ang_inclinacao || fabs(p.ang_inclinacao) > LIMITE) {
            m->instavel = 1;
            break;
        }
    }

    m->pico = m->pico / GRAUS_RADIANOS;
    return SIM_OK;
}

/* Ordem: ang_inicial, desejado, pert_b, pert_a, pert_t_ini, pert_t_fim, pert_min, pert_max, t_total */
const Cenario cen_auto[AT_N_CEN] = {
    { 10.0, 0.0, 0.0,  0.0, 0.0, 0.0, -1.0, 1.0, 5.0 },   /* A: 10 graus, sem vento */
    {  0.0, 0.0, 0.05, 0.0, 0.5, 1.0, -1.0, 1.0, 5.0 },   /* B: vento constante */
    {  0.0, 0.0, 0.0,  0.1, 0.5, 3.5, -1.0, 1.0, 6.0 }    /* C: rampa de vento */
};

double autotune_custo(double kp, double ki, double kd){
    Ganhos g = { kp, ki, kd, 0.0 };
    double total = 0.0;
    for (int i = 0; i < AT_N_CEN; i++) {
        Metricas m;
        if (simula(&cen_auto[i], &g, NULL, &m) != SIM_OK || m.instavel) return AT_CUSTO_INSTAVEL;
        total += AT_PESO_ITAE * m.itae + AT_PESO_PICO * m.pico + AT_PESO_IAE * m.iae;
    }
    return total;
}

Ganhos busca_grossa(void){
    double r_kp = pow(AT_KP_MAX / AT_KP_MIN, 1.0 / (AT_N_GRADE - 1));
    double r_ki = pow(AT_KI_MAX / AT_KI_MIN, 1.0 / (AT_N_GRADE - 1));
    double r_kd = pow(AT_KD_MAX / AT_KD_MIN, 1.0 / (AT_N_GRADE - 1));
    Ganhos melhor = { AT_KP_MIN, AT_KI_MIN, AT_KD_MIN, 1e30 };

    double kp = AT_KP_MIN;
    for (int i = 0; i < AT_N_GRADE; i++) {
        double ki = AT_KI_MIN;
        for (int j = 0; j < AT_N_GRADE; j++) {
            double kd = AT_KD_MIN;
            for (int k = 0; k < AT_N_GRADE; k++) {
                double c = autotune_custo(kp, ki, kd);
                if (c < melhor.custo) {
                    melhor.kp = kp;
                    melhor.ki = ki;
                    melhor.kd = kd;
                    melhor.custo = c;
                }
                kd *= r_kd;
            }
            ki *= r_ki;
        }
        kp *= r_kp;
    }
    return melhor;
}

Ganhos refina(Ganhos centro, double fator, int nivel){
    if (nivel == 0) return centro;

    double mult[3] = { 1.0 / fator, 1.0, fator };
    Ganhos melhor = centro;

    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            for (int k = 0; k < 3; k++) {
                double kp = centro.kp * mult[i];
                double ki = centro.ki * mult[j];
                double kd = centro.kd * mult[k];
                if (kp > AT_KP_MAX) kp = AT_KP_MAX;
                if (kp < AT_KP_MIN) kp = AT_KP_MIN;
                if (ki > AT_KI_MAX) ki = AT_KI_MAX;
                if (ki < AT_KI_MIN) ki = AT_KI_MIN;
                if (kd > AT_KD_MAX) kd = AT_KD_MAX;
                if (kd < AT_KD_MIN) kd = AT_KD_MIN;
                double c = autotune_custo(kp, ki, kd);
                if (c < melhor.custo) {
                    melhor.kp = kp; melhor.ki = ki; melhor.kd = kd; melhor.custo = c;
                }
            }
    return refina(melhor, sqrt(fator), nivel - 1);
}

int autotune(Ganhos *melhor){
    if (melhor == NULL) return 1;

    Ganhos g = busca_grossa();
    if (g.custo >= AT_CUSTO_INSTAVEL) return 1;

    /* passo inicial = razao entre dois pontos vizinhos da grade de Kp */
    *melhor = refina(g, pow(AT_KP_MAX / AT_KP_MIN, 1.0 / (AT_N_GRADE - 1)), AT_NIVEIS);
    return 0;
}