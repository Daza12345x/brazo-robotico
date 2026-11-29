#include "protocolo.h"
#include <cstdlib>
#include <cstdio>

namespace {
const char* kTipos[] = {"mover",  "home",  "pid",   "calibrar", "paro",
                         "rearmar", "ping", "telemetria", "ack", "error"};

bool es_tipo(const std::string& t) {
    for (size_t i = 0; i < sizeof(kTipos) / sizeof(kTipos[0]); ++i)
        if (t == kTipos[i]) return true;
    return false;
}

std::string recorta(const std::string& s) {
    size_t a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return "";
    return s.substr(a, s.find_last_not_of(" \t\r\n") - a + 1);
}

// Extrae el valor string de "clave" (con comillas) desde un objeto.
bool valor_str(const std::string& obj, const std::string& clave,
               std::string& fuera) {
    const std::string k = "\"" + clave + "\"";
    size_t p = obj.find(k);
    if (p == std::string::npos) return false;
    p = obj.find(':', p + k.size());
    if (p == std::string::npos) return false;
    size_t a = obj.find('"', p + 1);
    if (a == std::string::npos) return false;
    size_t b = obj.find('"', a + 1);
    if (b == std::string::npos) return false;
    fuera = obj.substr(a + 1, b - a - 1);
    return true;
}

// Extrae el sub-objeto de "clave" (balanceando llaves).
bool valor_obj(const std::string& obj, const std::string& clave,
               std::string& fuera) {
    const std::string k = "\"" + clave + "\"";
    size_t p = obj.find(k);
    if (p == std::string::npos) return false;
    p = obj.find(':', p + k.size());
    if (p == std::string::npos) return false;
    size_t a = obj.find('{', p + 1);
    if (a == std::string::npos) return false;
    int nivel = 0;
    for (size_t i = a; i < obj.size(); ++i) {
        if (obj[i] == '{') ++nivel;
        if (obj[i] == '}') --nivel;
        if (nivel == 0) {
            fuera = obj.substr(a, i - a + 1);
            return true;
        }
    }
    return false;
}

bool valor_num(const std::string& obj, const std::string& clave, double& fuera) {
    const std::string k = "\"" + clave + "\"";
    size_t p = obj.find(k);
    if (p == std::string::npos) return false;
    p = obj.find(':', p + k.size());
    if (p == std::string::npos) return false;
    const char* ini = obj.c_str() + p + 1;
    char* fin = nullptr;
    double v = std::strtod(ini, &fin);
    if (fin == ini) return false;
    fuera = v;
    return true;
}
}  // namespace

Mensaje decodificar_linea(const std::string& linea) {
    Mensaje m;
    const std::string s = recorta(linea);
    if (s.size() < 2 || s.front() != '{' || s.back() != '}') {
        m.error = "linea no es objeto JSON";
        return m;
    }
    if (!valor_str(s, "tipo", m.tipo) || !es_tipo(m.tipo)) {
        m.error = "tipo invalido o ausente";
        return m;
    }
    if (!valor_obj(s, "datos", m.datos)) {
        m.error = "datos ausente o no es objeto";
        return m;
    }
    m.valido = true;
    return m;
}

bool extraer_vector_q(const std::string& datos, double q[4]) {
    size_t p = datos.find("\"q\"");
    if (p == std::string::npos) return false;
    p = datos.find('[', p);
    if (p == std::string::npos) return false;
    const char* ini = datos.c_str() + p + 1;
    for (int i = 0; i < 4; ++i) {
        char* fin = nullptr;
        q[i] = std::strtod(ini, &fin);
        if (fin == ini) return false;
        ini = fin + 1;
    }
    return true;
}

bool extraer_pid(const std::string& datos, int& j, double& kp, double& ki,
                 double& kd) {
    double jj = 0;
    if (!valor_num(datos, "j", jj)) return false;
    if (!valor_num(datos, "kp", kp)) return false;
    if (!valor_num(datos, "ki", ki)) return false;
    if (!valor_num(datos, "kd", kd)) return false;
    j = int(jj);
    return j >= 0 && j < 5;
}

bool extraer_calib(const std::string& datos, int& j, int& adc_min,
                   int& adc_max, double& deg_min, double& deg_max) {
    double jj = 0, amin = 0, amax = 0;
    if (!valor_num(datos, "j", jj)) return false;
    if (!valor_num(datos, "adc_min", amin)) return false;
    if (!valor_num(datos, "adc_max", amax)) return false;
    if (!valor_num(datos, "deg_min", deg_min)) return false;
    if (!valor_num(datos, "deg_max", deg_max)) return false;
    j = int(jj);
    adc_min = int(amin);
    adc_max = int(amax);
    return j >= 0 && j < 5 && adc_max > adc_min;
}

std::string construir_telemetria(const double qreal[5], const double pwm[5],
                                 int estado, int codigo) {
    char b[320];
    std::snprintf(b, sizeof(b),
                  "{\"tipo\":\"telemetria\",\"datos\":{\"q_real\":[%.2f,%.2f,"
                  "%.2f,%.2f,%.2f],\"pwm\":[%.0f,%.0f,%.0f,%.0f,%.0f],"
                  "\"estado\":%d,\"codigo\":%d}}",
                  qreal[0], qreal[1], qreal[2], qreal[3], qreal[4], pwm[0],
                  pwm[1], pwm[2], pwm[3], pwm[4], estado, codigo);
    return std::string(b);
}

std::string construir_ack(const std::string& eco) {
    return "{\"tipo\":\"ack\",\"datos\":{\"eco\":\"" + eco + "\"}}";
}

std::string construir_error(int codigo, const std::string& detalle) {
    char b[256];
    std::snprintf(b, sizeof(b),
                  "{\"tipo\":\"error\",\"datos\":{\"codigo\":%d,\"detalle\":"
                  "\"%s\"}}",
                  codigo, detalle.c_str());
    return std::string(b);
}

std::string construir_mover(const double q[4]) {
    char b[160];
    std::snprintf(b, sizeof(b),
                  "{\"tipo\":\"mover\",\"datos\":{\"q\":[%.2f,%.2f,%.2f,%.2f]}}",
                  q[0], q[1], q[2], q[3]);
    return std::string(b);
}
