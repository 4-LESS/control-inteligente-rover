function cfg = crear_configuracion()
%CREAR_CONFIGURACION Raíz de composición: arma la configuración de todos los módulos.
%   cfg = crear_configuracion()
%
%   cfg.planta        config.parametros_planta()
%   cfg.controlador   config.parametros_controlador(geometria_nominal)
%   cfg.simulacion    config.parametros_simulacion()
%   cfg.estadisticos  config.parametros_estadisticos(geometria_nominal)
%
%   Es el único punto donde la planta cede información al controlador, y solo
%   la geometría nominal (planta.geometria_nominal). Para modificar una
%   calibración, edite la configuración de su módulo, no el flujo del experimento.
if isempty(which('config.parametros_planta'))
    startup;
end
cfg.planta = config.parametros_planta();
geo = planta.geometria_nominal(cfg.planta);
cfg.controlador = config.parametros_controlador(geo);
cfg.simulacion = config.parametros_simulacion();
cfg.estadisticos = config.parametros_estadisticos(geo);
end
