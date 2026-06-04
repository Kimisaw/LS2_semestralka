% --- Ověření navrženého regulátoru pro přenos P1c ---

% 1. Definice regulátoru (Zde zadejte vaše finální hodnoty z okna Preview)
s = tf('s');

% Příklad s ideálními hodnotami (pokud máte blok C už vyexportovaný 
% z aplikace ve Workspace, tyto dva řádky můžete smazat):
C = 0.0050876 * (s+4.494)/ s; 

% 2. Vytvoření otevřené smyčky s reálným modelem P1c (včetně zpoždění)
L = C * P2c;

% 3. Výpočet amplitudové (Gm) a fázové (Pm) bezpečnosti
[Gm, Pm, Wcg, Wcp] = margin(L);

% 4. Výpočet citlivostní funkce S = 1 / (1 + L)
S = feedback(1, L);

% OPRAVA: Nahrazení dopravního zpoždění Padého aproximací (např. 5. řádu)
S_pade = pade(S, 5);

% 5. Výpočet maximální citlivosti Ms (pomocí aproximovaného modelu)
Ms = norm(S_pade, inf);
% --- VÝPIS VÝSLEDKŮ ---
disp(' ');
disp('=== KONTROLA POŽADAVKŮ (Model P1c) ===');

% Amplitudová bezpečnost
fprintf('Amplitudová bezpečnost (Gm): %.2f (%.2f dB)\n', Gm, 20*log10(Gm));
if Gm > 2
    disp(' -> SPLNĚNO (Požadavek: Gm > 2)');
else
    disp(' -> NESPLNĚNO (Požadavek: Gm > 2)');
end

% Fázová bezpečnost
fprintf('Fázová bezpečnost (Pm):      %.2f°\n', Pm);
if Pm > 45
    disp(' -> SPLNĚNO (Požadavek: Pm > 45°)');
else
    disp(' -> NESPLNĚNO (Požadavek: Pm > 45°)');
end

% Maximální citlivost
fprintf('Maximální citlivost (Ms):    %.2f\n', Ms);
if Ms < 2
    disp(' -> SPLNĚNO (Požadavek: Ms < 2)');
else
    disp(' -> NESPLNĚNO (Požadavek: Ms < 2)');
end

fprintf('Frekvence překřížení (Wcp):  %.2f rad/s\n', Wcp);
disp('======================================');