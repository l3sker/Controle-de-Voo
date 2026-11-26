#include <stdio.h>
#include <math.h>
#include "controlador.h"
#include "config.h"

#define GRAUS(x)  ((x) * PI_C / 180.0)
#define ALFA_T    0.98
#define DT_T      0.005

static int total = 0, passou = 0;

#define VERIFICA(cond, msg) do { total++; \
    if (cond) passou++; else printf("FALHOU: %s\n", msg); } while (0)

static int quase(double a, double b, double tol) { return fabs(a - b) <= tol; }

int main(void)
{
    FiltroComp f;
    Leitura l;
    double ang = 0.0;
    int i;

    /* 0 graus, giro 0, acelerômetro 10 graus -> 0,2 graus */
    filtro_inicia(&f, ALFA_T, 0.0);
    l.giro = 0.0;  l.ang_acc = GRAUS(10.0);
    VERIFICA(filtro_atualiza(&f, &l, DT_T, &ang) == FILTRO_OK
             && quase(ang, GRAUS(0.2), 1e-9), "caso 1");

    /* já em 10 graus e sensores concordando -> continua em 10 */
    filtro_inicia(&f, ALFA_T, GRAUS(10.0));
    l.giro = 0.0;  l.ang_acc = GRAUS(10.0);
    filtro_atualiza(&f, &l, DT_T, &ang);
    VERIFICA(quase(ang, GRAUS(10.0), 1e-9), "caso 2");

    /* giro de 20 graus/s por um ciclo -> 0,098 graus */
    filtro_inicia(&f, ALFA_T, 0.0);
    l.giro = GRAUS(20.0);  l.ang_acc = 0.0;
    filtro_atualiza(&f, &l, DT_T, &ang);
    VERIFICA(quase(ang, GRAUS(0.098), 1e-9), "caso 3");

    /* entradas inválidas: dt zero, NaN, ponteiro nulo, alfa fora de faixa */
    filtro_inicia(&f, ALFA_T, GRAUS(5.0));
    l.giro = 0.0;  l.ang_acc = 0.0;
    VERIFICA(filtro_atualiza(&f, &l, 0.0, &ang) == FILTRO_ERRO_PARAM, "dt zero");
    VERIFICA(quase(f.angulo, GRAUS(5.0), 1e-12), "estado intacto apos erro");
    l.giro = NAN;
    VERIFICA(filtro_atualiza(&f, &l, DT_T, &ang) == FILTRO_ERRO_PARAM, "giro NaN");
    VERIFICA(filtro_atualiza(&f, NULL, DT_T, &ang) == FILTRO_ERRO_PARAM, "leitura nula");
    VERIFICA(filtro_inicia(&f, 1.5, 0.0) == FILTRO_ERRO_PARAM, "alfa invalido");

    /* teste de ouro: bias de 0,02 rad/s, drone parado em 0 */
    filtro_inicia(&f, ALFA_T, 0.0);
    l.giro = 0.02;  l.ang_acc = 0.0;
    for (i = 0; i < 2000; i++) filtro_atualiza(&f, &l, DT_T, &ang);
    VERIFICA(quase(ang, 0.0049, 1e-4), "erro estacionario ~0,28 graus");

    printf("%d de %d testes passaram\n", passou, total);
    return (passou == total) ? 0 : 1;
}