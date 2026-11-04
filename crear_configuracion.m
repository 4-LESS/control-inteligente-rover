function cfg = crear_configuracion()
%CREAR_CONFIGURACION Raíz de composición: arma la configuración de todos los módulos.
%   cfg = crear_configuracion()
%
%   cfg.planta        planta.configuracion()
%   cfg.controlador   controlador.configuracion(geometria_nominal)
%   cfg.simulacion    simulacion.configuracion()
%   cfg.estadisticos  estadisticos.configuracion(geometria_nominal)
%
%   Es el único punto donde la planta cede información al controlador, y solo
%   la geometría nominal (planta.geometria_nominal). Para modificar una
%   calibración, edite la configuración de su módulo, no el flujo del experimento.
cfg.planta = planta.configuracion();
geo = planta.geometria_nominal(cfg.planta);
cfg.controlador = controlador.configuracion(geo);
cfg.simulacion = simulacion.configuracion();
cfg.estadisticos = estadisticos.configuracion(geo);
end
