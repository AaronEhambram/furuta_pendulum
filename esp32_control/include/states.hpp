#ifndef STATES_HPP
#define STATES_HPP

enum class State : uint8_t {
    Referencing,          // Ruhezustand / Wartet auf Start
    SwingUp,   // Referenz / Sprungpunkt wird ermittelt
    Balancing,       // Normaler Mess- und Regelbetrieb
};

// Optional: Hilfsfunktion für Debug-Ausgaben (inline verhindert Mehrfachdefinitionen)
inline const char* toString(State state) {
    switch (state) {
        case State::Referencing: return "Referencing";
        case State::SwingUp:     return "SwingUp";
        case State::Balancing:   return "Balancing";
        default:                 return "Unknown";
    }
}

#endif // STATES_HPP