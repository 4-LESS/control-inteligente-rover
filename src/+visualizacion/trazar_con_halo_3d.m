function h = trazar_con_halo_3d(ax, x, y, z, lstyle, col, lw, halo_col, dz_halo)
plot3(ax, x, y, z - dz_halo, '-', 'Color', halo_col, 'LineWidth', lw + 2.6, 'HandleVisibility', 'off');
h = plot3(ax, x, y, z, lstyle, 'Color', col, 'LineWidth', lw);
end
