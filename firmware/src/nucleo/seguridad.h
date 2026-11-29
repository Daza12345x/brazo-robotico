// Seguridad: paro latched, fallos latched, timeout de comunicacion
// (recuperable) y deteccion de bloqueo. ISO C++.
#pragma once

enum class EstadoSeg { NORMAL = 0, FALLO = 1, PARO = 2 };

class Seguridad {
public:
    explicit Seguridad(unsigned long timeout_cmd_ms = 1000);
    // Fallo de canal (sensor, bloqueo...): latch a FALLO.
    void senalar_fallo(int codigo);
    // Parada de emergencia (comando 'paro'): latch a PARO.
    void paro();
    // Solo vuelve a NORMAL si la causa esta resuelta.
    bool rearmar(bool causa_resuelta);
    void comando_recibido(unsigned long ms);
    // Llamar cada ciclo: gestiona timeout.
    void latido(unsigned long ms);
    bool motores_habilitados() const;
    bool timeout_activo() const { return timeout_; }
    EstadoSeg estado() const { return estado_; }
    int codigo() const { return codigo_; }

    // Bloqueo: error grande + PWM saturado durante un tiempo. Devuelve true
    // cuando se cumple la condicion (el llamador hace senalar_fallo).
    bool detectar_bloqueo(double error_abs, double pwm_abs, double pwm_max,
                           double err_umbral, unsigned long duracion_ms,
                           unsigned long ms);

private:
    EstadoSeg estado_ = EstadoSeg::NORMAL;
    int codigo_ = 0;
    unsigned long timeout_ms_;
    unsigned long ultimo_cmd_ms_ = 0;
    bool timeout_ = false;
    bool hay_cmd_ = false;
    bool stall_armado_ = false;
    unsigned long stall_ini_ms_ = 0;
};
