function [] = generate_path(name_ws)
    % Crea una cartella per i file salvati
    outputDir = name_ws;
    if ~exist(outputDir, 'dir')
        mkdir(outputDir);
    end

    % Carica il file di input
    load([name_ws, '.mat']);

    % Trasformazione delle traiettorie
    real_traj1_permute = permute(real_traj1, [3 2 1]);  % Da 462x3 a 1x3x462
    real_traj2_permute = permute(real_traj2, [3 2 1]);
    real_traj3_permute = permute(real_traj3, [3 2 1]);

    % Orientamento nullo
    orient_permute = real_traj1_permute * 0;

    % Salva i file nella cartella dedicata
    save(fullfile(outputDir, "real_traj1_permute_trasf.mat"), "real_traj1_permute")
    save(fullfile(outputDir, "real_traj2_permute_trasf.mat"), "real_traj2_permute")
    save(fullfile(outputDir, "real_traj3_permute_trasf.mat"), "real_traj3_permute")
    save(fullfile(outputDir, "orient_permute_trasf.mat"), "orient_permute")

    % Salva anche un file cumulativo
    save(fullfile(outputDir, "merged_path.mat"), ...
        "real_traj1_permute", ...
        "real_traj2_permute", ...
        "real_traj3_permute", ...
        "orient_permute");
end

