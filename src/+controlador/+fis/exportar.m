function exportar(fis_bundle, out)
dir_fis = fullfile(out, 'fis');
dir_tab = fullfile(out, 'tablas_fis_estandar');
if ~exist(dir_fis, 'dir'), mkdir(dir_fis); end
if ~exist(dir_tab, 'dir'), mkdir(dir_tab); end

writeFIS(fis_bundle.fis_steering,       fullfile(dir_fis, 'fis1_steering.fis'));
writeFIS(fis_bundle.fis_regularization, fullfile(dir_fis, 'fis2_regularization.fis'));
writeFIS(fis_bundle.fis_speed,          fullfile(dir_fis, 'fis3_speed.fis'));
fprintf('[OK] Saved standard .fis files to: %s\n', dir_fis);

exportar_tablas_reglas(fis_bundle, dir_tab);
end

function exportar_tablas_reglas(fb, out_dir)
% Exporta tablas de reglas explicitas en formato CSV y LaTeX (booktabs)
fis_list = {fb.fis_steering, fb.fis_regularization, fb.fis_speed};
file_ids = {'fis1_steering', 'fis2_regularization', 'fis3_speed'};
titles   = { ...
    'FIS-1: Steering Gain-Scheduling and Slip Compensation Rule Base (Sugeno Order-0)', ...
    'FIS-2: ICR Dynamic Regularization and Actuator Damping Rule Base (Sugeno Order-0)', ...
    'FIS-3: Longitudinal Speed Supervisor Rule Base (Sugeno Order-0)' ...
};

tex_path = fullfile(out_dir, 'rule_tables.tex');
fid_tex = fopen(tex_path, 'w');
fprintf(fid_tex, '%% Auto-generated Standard Sugeno FIS Rule Tables (English, booktabs)\n\n');

for k = 1:3
    fis = fis_list{k};
    n_in  = numel(fis.Inputs);
    n_out = numel(fis.Outputs);
    n_r   = numel(fis.Rules);

    fprintf('=== %s ===\n', titles{k});
    disp(showrule(fis));

    % Construir tabla MATLAB para CSV
    col_names = cell(1, 1 + n_in + n_out);
    col_names{1} = 'Rule';
    for i = 1:n_in,  col_names{1 + i}        = char(fis.Inputs(i).Name);  end
    for o = 1:n_out, col_names{1 + n_in + o} = char(fis.Outputs(o).Name); end

    rows = cell(n_r, 1 + n_in + n_out);
    for r = 1:n_r
        rows{r, 1} = sprintf('R%d', r);
        ant = fis.Rules(r).Antecedent;
        con = fis.Rules(r).Consequent;
        for i = 1:n_in
            mf = fis.Inputs(i).MembershipFunctions(ant(i));
            rows{r, 1 + i} = char(mf.Name);
        end
        for o = 1:n_out
            mf = fis.Outputs(o).MembershipFunctions(con(o));
            rows{r, 1 + n_in + o} = sprintf('%s (%.3f)', char(mf.Name), mf.Parameters);
        end
    end

    T = cell2table(rows, 'VariableNames', col_names);
    writetable(T, fullfile(out_dir, [file_ids{k}, '_rules.csv']));

    % Escribir tabla LaTeX
    fprintf(fid_tex, '\\begin{table}[htbp]\n\\centering\n\\small\n');
    fprintf(fid_tex, '\\caption{%s}\n', titles{k});
    fprintf(fid_tex, '\\label{tab:%s_rules}\n', file_ids{k});
    col_spec = ['l', repmat('c', 1, n_in + n_out)];
    fprintf(fid_tex, '\\begin{tabular}{%s}\n\\toprule\n', col_spec);
    for c = 1:numel(col_names)
        if c > 1, fprintf(fid_tex, ' & '); end
        fprintf(fid_tex, '\\textbf{%s}', strrep(col_names{c}, '_', '\_'));
    end
    fprintf(fid_tex, ' \\\\\n\\midrule\n');
    for r = 1:n_r
        for c = 1:size(rows, 2)
            if c > 1, fprintf(fid_tex, ' & '); end
            fprintf(fid_tex, '%s', strrep(rows{r, c}, '_', '\_'));
        end
        fprintf(fid_tex, ' \\\\\n');
    end
    fprintf(fid_tex, '\\bottomrule\n\\end{tabular}\n\\end{table}\n\n');
end

fclose(fid_tex);
end
