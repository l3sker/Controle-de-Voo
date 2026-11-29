#include <stdio.h>
#include "raylib.h"
#define RAYGUI_IMPLEMENTATION
#include "raygui.h"
#include "config.h"
#include "planta.h"
#include "controlador.h"
#include "simulacao.h"
#define LARGURA    900
#define ALTURA     600
#define N_CAMPOS   7
#define VELOCIDADE 0.25   /* 1.0 = tempo real, 0.25 = camera lenta */
typedef enum { ENTRADA, SIMULACAO } Estado;

/* desenha o drone com o centro na origem (0,0); o nariz fica a direita */
static void desenha_drone(void){
    DrawLineEx((Vector2){-190, 0}, (Vector2){190, 0}, 6, BLACK);         /* braco */

    DrawLineEx((Vector2){-220, -48}, (Vector2){-110, -48}, 6, BLACK);    /* helice de tras */
    DrawLineEx((Vector2){110, -48},  (Vector2){220, -48},  6, ORANGE);   /* helice da frente */

    DrawRectangleRec((Rectangle){-182, -37, 34, 34}, BLACK);             /* motor de tras */
    DrawRectangleRec((Rectangle){-178, -33, 26, 26}, RAYWHITE);
    DrawRectangleRec((Rectangle){148, -37, 34, 34}, BLACK);              /* motor da frente */
    DrawRectangleRec((Rectangle){152, -33, 26, 26}, RAYWHITE);

    DrawRectangleRounded((Rectangle){-75, -32, 150, 64}, 0.3f, 8, BLACK);   /* corpo */
    DrawRectangleRounded((Rectangle){-70, -27, 140, 54}, 0.3f, 8, RAYWHITE);
}

int main(void){
    /* autoajuste antes de abrir a janela */
    Ganhos g;
    if (autotune(&g) != 0){
        printf("Erro no autoajuste\n");
        return 1;
    }

    /* ordem: 0=b, 1=a, 2=t_ini, 3=t_fim, 4=minimo, 5=maximo, 6=ang_ini */
    const char *nomes[N_CAMPOS]    = {"b", "a", "t_ini", "t_fim", "minimo", "maximo", "ang_ini"};
    const char *unidades[N_CAMPOS] = {"N.m", "N.m/s", "s", "s", "N.m", "N.m", "graus"};
    char  texto[N_CAMPOS][32] = {"0.0", "0.3", "1.0", "3.0", "-1.0", "1.0", "0.0"};
    float valor[N_CAMPOS]     = {0.0f, 0.3f, 1.0f, 3.0f, -1.0f, 1.0f, 0.0f};
    bool  editando[N_CAMPOS]  = {false};

    const char *erro = "";
    Estado estado = ENTRADA;

    /* variaveis da simulacao */
    Cenario    c = {0};
    Planta     planta;
    Leitura    leitura;
    FiltroComp filtro;
    Pid        pid;
    double t = 0.0, delta = 0.0, acumulador = 0.0;
    double ang_est = 0.0, vel_corr = 0.0;
    FILE  *csv = NULL;

    /* camera 2D: o centro da janela vira a origem e a rotacao inclina o drone */
    Camera2D cam = {0};
    cam.offset = (Vector2){LARGURA / 2.0f, ALTURA / 2.0f};
    cam.zoom = 1.0f;

    SetConfigFlags(FLAG_MSAA_4X_HINT);   /* suaviza as bordas do drone */
    InitWindow(LARGURA, ALTURA, "Drone - arfagem");
    SetTargetFPS(30);

    while (!WindowShouldClose()){
        BeginDrawing();
        ClearBackground(RAYWHITE);

        if (estado == ENTRADA){
            DrawText("Perturbacao no drone", 250, 50, 24, BLACK);
            DrawText(TextFormat("Os motores seguram ate %.2f N.m", 2.0 * D_BRACO * DELTA_MAX),
                     250, 85, 20, GRAY);

            for (int i = 0; i < N_CAMPOS; i++){
                int y = 120 + i * 45;
                DrawText(nomes[i], 250, y + 7, 20, BLACK);
                if (GuiValueBoxFloat((Rectangle){380, y, 120, 30}, "", texto[i], &valor[i], editando[i]))
                    editando[i] = !editando[i];
                DrawText(unidades[i], 515, y + 7, 20, GRAY);
            }

            if (GuiButton((Rectangle){380, 440, 120, 35}, "Iniciar")) {
                erro = "";
                if (!(valor[2] >= 0.0f))
                    erro = "Erro: t_ini nao pode ser negativo";
                else if (!(valor[3] > valor[2]))
                    erro = "Erro: t_fim deve ser maior que t_ini";
                else if (!(valor[4] < valor[5]))
                    erro = "Erro: minimo deve ser menor que maximo";
                else if (!(valor[6] >= -60.0f && valor[6] <= 60.0f))
                    erro = "Erro: ang_ini deve ficar entre -60 e 60 graus";
                else if ((csv = fopen("dados/teste_janela.csv", "w")) == NULL)
                    erro = "Erro: nao foi possivel criar dados/teste_janela.csv";
                else{
                    fprintf(csv, "tempo,angulo_real,angulo_estimado,desejado,delta,perturbacao\n");

                    /* monta o cenario e prepara a simulacao */
                    c.pert_b     = valor[0];
                    c.pert_a     = valor[1];
                    c.pert_t_ini = valor[2];
                    c.pert_t_fim = valor[3];
                    c.pert_min   = valor[4];
                    c.pert_max   = valor[5];

                    sensores_inicia();
                    planta_inicia(&planta, valor[6]);
                    filtro_inicia(&filtro, ALFA, planta.ang_inclinacao);
                    pid_inicia(&pid, g.kp, g.ki, g.kd);
                    t = 0.0;
                    delta = 0.0;
                    acumulador = 0.0;

                    estado = SIMULACAO;
                }
            }

            DrawText(erro, 250, 490, 20, RED);
        }
        else{
            /* cofre de tempo: um passo de fisica a cada DT */
            acumulador += GetFrameTime() * VELOCIDADE;
            while (acumulador >= DT){
                double tau = perturbacao(&c, t);
                sensor_ler(&leitura, &planta);
                filtro_atualiza(&filtro, &leitura, DT, &ang_est, &vel_corr);
                pid_calcula(&pid, 0.0, ang_est, vel_corr, DT, &delta);
                fprintf(csv, "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",
                        t, planta.ang_inclinacaoGraus, ang_est / GRAUS_RADIANOS, 0.0, delta, tau);
                planta_passo(&planta, tau, delta);
                t += DT;
                acumulador -= DT;
            }

            DrawLine(0, ALTURA / 2, LARGURA, ALTURA / 2, GRAY);   /* eixo horizontal */

            /* angulo positivo = nariz para cima, por isso o sinal de menos */
            cam.rotation = -(float)planta.ang_inclinacaoGraus;
            BeginMode2D(cam);
            desenha_drone();
            EndMode2D();

            DrawText(TextFormat("Angulo real: %.2f graus", planta.ang_inclinacaoGraus),
                     20, 20, 30, BLACK);
        }
        EndDrawing();
    }
    if (csv != NULL) fclose(csv);
    CloseWindow();
    return 0;
}