%% MOB-AIR Thermal Camera Analysis (FLIR Lepton 3.5 on PureThermal 3)
% Two-phase mission: search high (N_detect px), descend to confirm (N_confirm px).
% Covers: GSD, footprint, speed limits (coverage vs blur), processing rate
% (incl. the 10 Hz question), altitude sweep, height limit vs required pixels,
% overlap tables, low-speed (1-2 m/s) case, FFC gaps, lane spacing,
% search time, and FOV-widening options.
%
% Method follows ME311 Camera Selection Example (ground patch, overlap, AFOV).
% Units: meters, seconds, degrees unless noted.
clear; clc; close all;

%% ===================== 1. INPUTS =====================
% --- Camera: FLIR Lepton 3.5 (Engineering Datasheet Rev 400) ---
Nx      = 160;      % horizontal pixels (cross-track)
Ny      = 120;      % vertical pixels (along-track, short side along flight)
HFOV    = 57;       % horizontal field of view [deg]
fps_cam = 8.6;      % effective unique frame rate [Hz] (export limited)
tau     = 0.012;    % detector thermal time constant [s] (~12 ms)
t_FFC   = 0.9;      % FFC freeze duration [s] (23 frames @ 26 Hz)

% --- Mission (two-phase: search high, confirm low) ---
target    = 0.3;    % target size [m] (head in water)
h_cap     = 15;     % max allowed altitude [m]
N_detect  = 1;      % px on head needed to flag a hit (search phase)
N_confirm = 10;     % px on head needed to confirm (confirm phase)
v_search  = 2;      % search speed [m/s]
overlap   = 0.5;    % required along-track overlap (fraction)
r_proc    = 1;      % processing rate [Hz]
area      = 100*100;% search area for time estimates [m^2]
% --- Confirm-phase assumptions (CHECK vs drone specs) ---
v_desc    = 1;      % descent rate [m/s] (assumed)
v_climb   = 1;      % climb rate [m/s] (assumed)
t_dwell   = 3;      % hover time to confirm [s] (~26 frames @ 8.6 Hz)
pos_err   = 2;      % hit position uncertainty [m] (GPS + drift, assumed)
N_hits    = 3;      % expected hits incl. false alarms (assumed)

%% ===================== 2. CORE EQUATIONS =====================
% GSD = 2*h*tan(HFOV/2)/Nx   -> linear in h
k      = 2*tand(HFOV/2)/Nx;            % GSD per meter of altitude [m/px per m]
GSDf   = @(h) k.*h;                    % ground sample distance [m/px]
Lalong = @(h) Ny*GSDf(h);              % footprint along track [m]
Lcross = @(h) Nx*GSDf(h);              % footprint cross track (swath) [m]
pxOn   = @(h,tgt) tgt./GSDf(h);        % pixels across target
vCov   = @(h,r,ov) (1-ov).*Lalong(h).*r;  % coverage speed limit [m/s]
vBlur  = @(h) GSDf(h)./tau;            % blur speed limit (1 px) [m/s]
blurPx = @(h,v) v.*tau./GSDf(h);       % blur in pixels
ovlp   = @(h,v,r) 1 - v./(r.*Lalong(h));  % actual overlap
hMax   = @(tgt,N) tgt./(N*k);          % max altitude for N px on target
rMin   = @(h,v,ov) v./((1-ov).*Lalong(h)); % min processing rate for overlap

%% ===================== 3. TWO-PHASE MISSION =====================
% Phase 1: search at highest altitude that still gives N_detect px (capped).
% Phase 2: on a hit, descend to altitude giving N_confirm px, hover, confirm.
h_search  = min(hMax(target,N_detect), h_cap);
h_confirm = hMax(target,N_confirm);
h = h_search;                          % used by later sections
r_eff = min(r_proc, fps_cam);

fprintf('==== TWO-PHASE MISSION ====\n');
fprintf('PHASE 1 - SEARCH\n');
fprintf('  Altitude for %d px     = %.1f m -> capped at %.1f m\n', N_detect, hMax(target,N_detect), h_search);
fprintf('  px on head             = %.1f px (need %d)\n', pxOn(h_search,target), N_detect);
fprintf('  Swath                  = %.1f m\n', Lcross(h_search));
fprintf('  Speed limit            = %.1f m/s (cov %.1f, blur %.1f) -> flying %.1f m/s\n', ...
    min(vCov(h_search,r_eff,overlap),vBlur(h_search)), vCov(h_search,r_eff,overlap), vBlur(h_search), v_search);
fprintf('  Overlap @ %.1f m/s      = %.0f%%\n', v_search, 100*ovlp(h_search,v_search,r_eff));
t_search = area/(Lcross(h_search)*v_search);
fprintf('  Search time (area)     = %.1f min\n', t_search/60);

fprintf('PHASE 2 - CONFIRM\n');
fprintf('  Confirm altitude       = %.2f m (%d px on head)\n', h_confirm, N_confirm);
fprintf('  Footprint              = %.1f x %.1f m\n', Lalong(h_confirm), Lcross(h_confirm));
fprintf('  Fits position error?   = %s (needs >= %.1f m, have %.1f m short side)\n', ...
    string(Lalong(h_confirm) >= 2*pos_err), 2*pos_err, Lalong(h_confirm));
t_hit = (h_search-h_confirm)/v_desc + t_dwell + (h_search-h_confirm)/v_climb;
fprintf('  Time per hit           = %.1f s (down %.1f + dwell %.1f + up %.1f)\n', ...
    t_hit, (h_search-h_confirm)/v_desc, t_dwell, (h_search-h_confirm)/v_climb);

t_total = t_search + N_hits*t_hit;
fprintf('TOTAL (%d hits)          = %.1f min\n', N_hits, t_total/60);
fprintf('Compare: search whole area at %.2f m = %.1f min\n\n', h_confirm, area/(Lcross(h_confirm)*v_search)/60);
% NOTE: 1 px detection relies on a hot head raising one pixel's reading.
% Expect false alarms (glint, debris, birds) -> N_hits drives total time.

%% ===================== 3b. BASELINE @ SEARCH ALTITUDE =====================
vmax  = min(vCov(h,r_eff,overlap), vBlur(h));
fprintf('==== BASELINE: h = %.1f m, r = %.1f Hz, overlap = %.0f%% ====\n', h, r_eff, overlap*100);
fprintf('GSD              = %.3f m/px\n', GSDf(h));
fprintf('Pixels on target = %.1f px (%.2f m target)\n', pxOn(h,target), target);
fprintf('Footprint        = %.1f m (along) x %.1f m (cross)\n', Lalong(h), Lcross(h));
fprintf('v_cov            = %.1f m/s\n', vCov(h,r_eff,overlap));
fprintf('v_blur           = %.1f m/s\n', vBlur(h));
fprintf('Max speed        = %.1f m/s\n', vmax);
fprintf('Blur takes over above r = %.2f Hz\n\n', vBlur(h)/((1-overlap)*Lalong(h)));

%% ===================== 4. PROCESSING RATE CASES (incl. 10 Hz) =====================
% Camera only provides 8.6 unique fps -> any request above is capped.
rates = [1 2 3 10];
fprintf('==== PROCESSING RATE CASES @ %.0f m ====\n', h);
fprintf('%8s %8s %10s %10s %10s %12s\n','Req Hz','Eff Hz','v_cov','v_blur','v_max','Overlap@vmax');
for r = rates
    re = min(r, fps_cam);
    vc = vCov(h,re,overlap); vb = vBlur(h); vm = min(vc,vb);
    fprintf('%8.1f %8.1f %10.1f %10.1f %10.1f %11.0f%%\n', r, re, vc, vb, vm, 100*ovlp(h,vm,re));
end
fprintf('-> 10 Hz is capped to %.1f Hz by the camera; blur limits speed anyway.\n\n', fps_cam);

%% ===================== 5. ALTITUDE SWEEP =====================
hs = [4.42 10 15 20 25 30];
fprintf('==== ALTITUDE SWEEP (r = %.1f Hz, %.0f%% overlap) ====\n', r_eff, overlap*100);
fprintf('%6s %8s %8s %8s %8s %8s %8s\n','h [m]','GSD','px','Swath','v_cov','v_blur','v_max');
for hh = hs
    fprintf('%6.1f %8.3f %8.1f %8.1f %8.1f %8.1f %8.1f\n', hh, GSDf(hh), pxOn(hh,target), ...
        Lcross(hh), vCov(hh,r_eff,overlap), vBlur(hh), min(vCov(hh,r_eff,overlap),vBlur(hh)));
end
fprintf('\n');

%% ===================== 6. HEIGHT LIMIT vs REQUIRED PIXELS =====================
Nlist = [1 2 3 4 10];
fprintf('==== MAX ALTITUDE vs REQUIRED PIXELS (%.2f m head) ====\n', target);
fprintf('%6s %10s\n','N px','h_max [m]');
for N = Nlist
    fprintf('%6d %10.1f\n', N, hMax(target,N));
end
fprintf('(FAA Part 107 ceiling = 122 m AGL; camera is the real limit)\n\n');

%% ===================== 7. OVERLAP TABLES =====================
speeds = [1 2 2.5];
rlist  = [1 2 fps_cam];
for hh = [h_confirm h_search]
    fprintf('==== OVERLAP @ h = %.2f m (L_along = %.1f m) ====\n', hh, Lalong(hh));
    fprintf('%8s', 'v\r'); fprintf('%9.1f Hz', rlist); fprintf('\n');
    for v = speeds
        fprintf('%6.1f  ', v); fprintf('%11.0f%%', 100*ovlp(hh,v,rlist)); fprintf('\n');
    end
    fprintf('Min rate for %.0f%% overlap @ 2 m/s: %.2f Hz\n', overlap*100, rMin(hh,2,overlap));
    fprintf('Lane spacing: %.1f m (50%% side), %.1f m (20%% side)\n\n', 0.5*Lcross(hh), 0.8*Lcross(hh));
end

%% ===================== 8. LOW-SPEED CASE (1-2 m/s) =====================
fprintf('==== LOW SPEED 1-2 m/s ====\n');
fprintf('%6s %6s %8s %10s %10s %12s\n','h','v','blur px','r_min Hz','looks/pt','100x100 [min]');
for hh = [h_confirm 10 h_search]
    for v = [1 2]
        looks = Lalong(hh)/(v/fps_cam);              % times each point seen at full fps
        tSearch = area/(Lcross(hh)*v)/60;            % no turns, no side overlap
        fprintf('%6.2f %6.1f %8.2f %10.2f %10.0f %12.1f\n', hh, v, blurPx(hh,v), ...
            rMin(hh,v,overlap), looks, tSearch);
    end
end
fprintf('Lowest altitude with <1 px blur @ 2 m/s: %.1f m\n\n', 2*tau/k);

%% ===================== 9. FFC GAP CHECK =====================
fprintf('==== FFC FREEZE (%.1f s) vs OVERLAP ====\n', t_FFC);
fprintf('%6s %6s %6s %10s %12s %8s\n','h','v','r','FFC gap','Overlap dist','OK?');
cases = [15 6.1 1; 15 8.5 fps_cam; 15 2 1; 4.42 2 1; 4.42 2 2; 4.42 1 1];
for i = 1:size(cases,1)
    hh = cases(i,1); v = cases(i,2); r = cases(i,3);
    gap = v*t_FFC; ovd = Lalong(hh) - v/r;
    ok = 'YES'; if gap >= ovd, ok = 'NO'; end
    fprintf('%6.2f %6.1f %6.1f %10.1f %12.1f %8s\n', hh, v, r, gap, ovd, ok);
end
fprintf('Fix: manual/external FFC mode, trigger during lane turns.\n\n');

%% ===================== 10. FOV OPTIONS =====================
fprintf('==== FOV OPTIONS @ %.0f m ====\n', h);
% name, HFOV, Nx (usable)
opts = {'Lepton 3.5 (57 deg)',57,160; 'Lepton 3.1R (95 deg)',95,160; ...
        'Lepton UW (160 deg)',160,120; 'Boson 640 (95 deg, assumed)',95,640};
fprintf('%-30s %8s %8s %8s\n','Camera','Swath','GSD','px');
for i = 1:size(opts,1)
    sw = 2*h*tand(opts{i,2}/2); g = sw/opts{i,3};
    fprintf('%-30s %8.1f %8.3f %8.1f\n', opts{i,1}, sw, g, target/g);
end
fprintf('(3.1R has up to 55%% barrel distortion; UW 92%% -> edges worse)\n\n');

% Off-nadir (tilted gimbal / sweep / 2 cameras): GSD grows as 1/cos^2
IFOV = deg2rad(HFOV)/Nx;
GSDth = @(th) h*IFOV./cosd(th).^2;
fprintf('==== OFF-NADIR GSD @ %.0f m (tilt / sweep) ====\n', h);
fprintf('%8s %10s %8s %8s\n','theta','ground m','GSD','px');
for th = [0 28.5 38 50]
    fprintf('%8.1f %10.1f %8.3f %8.1f\n', th, h*tand(th), GSDth(th), target/GSDth(th));
end
Nmin = 2;
thMax = acosd(sqrt(h*IFOV/(target/Nmin)));
fprintf('Max swath keeping >= %d px everywhere: %.1f m (theta = %.1f deg) vs %.1f m nadir\n\n', ...
    Nmin, 2*h*tand(thMax), thMax, Lcross(h));

%% ===================== 11. PLOTS =====================
hv = linspace(2,30,200);

figure('Name','Speed limits vs altitude');
plot(hv, vCov(hv,1,overlap),'LineWidth',1.5); hold on;
plot(hv, vCov(hv,fps_cam,overlap),'LineWidth',1.5);
plot(hv, vBlur(hv),'k','LineWidth',2);
xline(15,'--','15 m cap'); xline(h_confirm,'--','confirm');
yline(2,':','2 m/s');
xlabel('Altitude [m]'); ylabel('Speed [m/s]'); ylim([0 30]); grid on;
legend('v_{cov} @ 1 Hz','v_{cov} @ 8.6 Hz','v_{blur} (1 px)','Location','northwest');
title('Max speed: lower of coverage and blur limits');

figure('Name','Pixels on target vs altitude');
plot(hv, pxOn(hv,target),'LineWidth',1.5); hold on;
yline(N_detect,'--','detect'); yline(N_confirm,'--','confirm');
xline(15,'--','15 m cap');
xlabel('Altitude [m]'); ylabel('Pixels on head'); ylim([0 20]); grid on;
title(sprintf('Resolution vs altitude (Lepton 3.5, %.2f m head)', target));

figure('Name','Swath and search time');
yyaxis left;  plot(hv, Lcross(hv),'LineWidth',1.5); ylabel('Swath [m]');
yyaxis right; plot(hv, area./(Lcross(hv)*2)/60,'LineWidth',1.5); ylabel('100x100 m search @ 2 m/s [min]');
xlabel('Altitude [m]'); grid on; title('Coverage trade-off');

figure('Name','Two-phase mission time');
nh = 0:10;
plot(nh, (t_search + nh*t_hit)/60,'LineWidth',1.5); hold on;
yline(area/(Lcross(h_confirm)*v_search)/60,'--','Search all at confirm alt');
xlabel('Number of hits (incl. false alarms)'); ylabel('Total time [min]'); grid on;
title(sprintf('Search @ %.0f m + confirm @ %.1f m (%.0f m x %.0f m area)', h_search, h_confirm, sqrt(area), sqrt(area)));
