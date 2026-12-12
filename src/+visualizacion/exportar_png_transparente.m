function exportar_png_transparente(fig, filepath, dpi)
% Genera PNG con transparencia real y antialiasing exacto via renderizado dual
% (fondo blanco + fondo negro) y recorta margenes transparentes sobrantes.
set(fig, 'InvertHardcopy', 'off', 'PaperPositionMode', 'auto');
ax_all = findall(fig, 'Type', 'axes');
set(ax_all, 'Color', 'none');

tmp_w = [tempname, '_w.png'];
tmp_b = [tempname, '_b.png'];
res_flag = sprintf('-r%d', dpi);

set(fig, 'Color', [1 1 1]);
drawnow;
print(fig, tmp_w, '-dpng', res_flag);

set(fig, 'Color', [0 0 0]);
drawnow;
print(fig, tmp_b, '-dpng', res_flag);

Iw = double(imread(tmp_w)) / 255;
Ib = double(imread(tmp_b)) / 255;
delete(tmp_w); delete(tmp_b);

h = min(size(Iw, 1), size(Ib, 1));
w = min(size(Iw, 2), size(Ib, 2));
Iw = Iw(1:h, 1:w, 1:3);
Ib = Ib(1:h, 1:w, 1:3);

alpha = 1 - mean(Iw - Ib, 3);
alpha = min(max(alpha, 0), 1);

rgb = zeros(size(Ib));
valid = alpha > 1e-4;
for ch = 1:3
    plane = zeros(h, w);
    ib_c = Ib(:,:,ch);
    plane(valid) = ib_c(valid) ./ alpha(valid);
    rgb(:,:,ch) = min(max(plane, 0), 1);
end

[rr, cc] = find(alpha > 0.01);
if ~isempty(rr)
    pad = 20;
    r1 = max(1, min(rr) - pad); r2 = min(h, max(rr) + pad);
    c1 = max(1, min(cc) - pad); c2 = min(w, max(cc) + pad);
    rgb   = rgb(r1:r2, c1:c2, :);
    alpha = alpha(r1:r2, c1:c2);
end

imwrite(rgb, filepath, 'Alpha', alpha);
end
