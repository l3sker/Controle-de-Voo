#include <stdio.h>
#include "planta.h"
#include "config.h"
#include "controlador.h"

int main(void)
{
    Planta planta; Leitura leitura; FiltroComp filtro;
    double ang_est = 0.0, soma_erro = 0.0;
    int i, n = 0;

    sensores_inicia();
    planta_inicia(&planta, 10.0);
    sensor_ler(&leitura, &planta);
    filtro_inicia(&filtro, ALFA, leitura.ang_acc);   /* comeca no 1o acelerometro */

    for (i = 0; i < 2000; i++) {
        planta_passo(&planta, 0.0, 0.0);
        sensor_ler(&leitura, &planta);
        filtro_atualiza(&filtro, &leitura, DT, &ang_est);
        if (i >= 1000) { soma_erro += ang_est - planta.ang_inclinacao; n++; }
    }
    printf("real: %.4f rad | estimado: %.4f rad\n", planta.ang_inclinacao, ang_est);
    printf("erro medio do filtro (5 a 10 s): %.5f rad\n", soma_erro / n);
    printf("esperado so pelo bias: %.5f rad\n", BIAS * ALFA * DT / (1.0 - ALFA));
    return 0;
}