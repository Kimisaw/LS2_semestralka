clear;
clc;
%% Inicializace přenosů

load("přenosy\P1fcnal.mat");
load("přenosy\P2fcnal.mat");

P1omega = tf(P1delayed);  %momenty na rychlost
P1omegaD = P1omega.Denominator{1,1};
P1omegaN = P1omega.Numerator{1,1};
P2omega = tf(P2delayed);
P2omegaD = P2omega.Denominator{1,1};
P2omegaN = P2omega.Numerator{1,1};
clear P1delayed;
clear P2delayed;

%% Hodnoty
weight = 1;
%% Simulink
simulink;
%% Preparace kombinace přenosu
