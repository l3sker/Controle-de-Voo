set encoding utf8
set datafile separator ","
set decimalsign ","
set terminal pngcairo size 900,500 font "Arial,11"
set output "graficos/janela.png"

set title "Ângulo do drone durante a simulação"
set xlabel "Tempo (s)"
set ylabel "Ângulo de arfagem (graus)"
set grid
set key top right

plot "dados/teste_janela.csv" skip 1 using 1:2 with lines lw 2 lc rgb "#1F6FD6" title "Ângulo real", \
     "dados/teste_janela.csv" skip 1 using 1:4 with lines dt 2 lc "black" title "Desejado"