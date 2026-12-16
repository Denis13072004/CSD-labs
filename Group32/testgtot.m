
%% SIMULATION DE GTOT : STEP DE 6V A 7V

clear;
clc;
close all;

%% 1. Definition de la fonction de transfert

s = tf('s');

G1 = 3.994/(1.802*s^2 + s);
G2 = 1.2/(0.15*s + 1);

Gtot = G1*G2;

disp('Fonction de transfert Gtot :');
Gtot

%% 2. Definition de l'entree

t = 0:0.01:20;      % Temps de simulation
u = ones(size(t));  % Echelon de 1V

%% 3. Simulation

% Reponse a un echelon de 1V
[y,t] = lsim(Gtot,u,t);

% Ajout du point de fonctionnement de 6V
y_total = y + 6;

%% 4. Affichage de la reponse

figure;

plot(t,y_total,'b','LineWidth',2);
hold on;

% Entree de 6V a 7V
plot(t,7*ones(size(t)),'r--','LineWidth',1.5);
plot(t,6*ones(size(t)),'k:','LineWidth',1.5);

xlabel('Temps (s)');
ylabel('Tension (V)');

title('Reponse de Gtot a un echelon de 6V a 7V');

legend('Sortie simulee','Entree apres echelon (7V)',...
       'Point de fonctionnement (6V)');

grid on;
ylim([5.5 8]);

%% 5. Informations sur le systeme

disp('Pôles de Gtot :');
pole(Gtot)

disp('Gain statique :');
dcgain(Gtot)
