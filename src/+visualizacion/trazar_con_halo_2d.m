function h = trazar_con_halo_2d(ax, x, y, lstyle, col, lw, halo_col)
plot(ax, x, y, '-', 'Color', halo_col, 'LineWidth', lw + 2.4, 'HandleVisibility', 'off');
h = plot(ax, x, y, lstyle, 'Color', col, 'LineWidth', lw);
end
