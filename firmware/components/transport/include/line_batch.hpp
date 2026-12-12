// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Dirk Tostmann

#pragma once

#include "transport.hpp"
#include <cstdlib>
#include <cstring>

namespace culfw32 {

// LineBatch — sammelt die Zeilen einer langen Ausgabe (`??`, `?dump`,
// JSON-dump, JSON-Live-Push) zu Bloecken von Transport::batch_bytes().
//
// Grund ist der Heap: lwIP belegt fuer jeden send() auf einer
// TCP_NODELAY-Verbindung einen Puffer in voller Segmentgroesse (1,5 KB, auch
// fuer 30 Byte) und haelt ihn, bis der Client quittiert -- bis zu 16 davon,
// also ~25 KB je Client. Drei Clients brauchten so den Heap auf: zugleich `??`
// liess 96 Byte uebrig, einmal war der Stick danach ~19 min nicht im Netz; nur
// den Live-Push mithoeren liess 3 KB, alle drei wurden getrennt (gemessen
// 12.12.2026 an 0.2.31).
//
// Aufrufer uebergeben die LineBatch statt des Transports. Ein Block endet
// immer hinter einem write(): was andere Tasks zwischen zwei Bloecken
// schreiben, steht zwischen zwei Zeilen. Der Rest geht mit flush() oder dem
// Destruktor hinaus. Wer sammelt, haelt Zeilen zurueck -- nur fuer Ausgaben am
// Stueck verwenden, nicht ueber Wartezeiten hinweg.
//
// Transports mit batch_bytes() == 0 (USB, UART, WebSocket: je Zeile ein Frame)
// bekommen jede Zeile einzeln, ebenso alle, wenn kein Block zu haben ist. Bei
// WebSocket haengt lwIP die Frames selbst aneinander, solange eine Quittung
// aussteht: der httpd setzt TCP_NODELAY nicht.
class LineBatch final : public Transport {
public:
    explicit LineBatch(Transport* t) : t_(t), cap_(t->batch_bytes()) {}
    ~LineBatch() override {
        flush();
        std::free(buf_);
    }
    LineBatch(const LineBatch&) = delete;
    LineBatch& operator=(const LineBatch&) = delete;

    esp_err_t write(std::span<const uint8_t> line) override {
        if (cap_ > 0 && !buf_) {
            buf_ = static_cast<uint8_t*>(std::malloc(cap_));
            if (!buf_) cap_ = 0;
        }
        if (!buf_) return t_->write(line);
        if (len_ + line.size() > cap_) {
            if (auto e = flush(); e != ESP_OK) return e;
            if (line.size() > cap_) return t_->write(line);
        }
        std::memcpy(buf_ + len_, line.data(), line.size());
        len_ += line.size();
        return ESP_OK;
    }

    esp_err_t flush() {
        if (len_ == 0) return ESP_OK;
        const size_t n = len_;
        len_ = 0;
        return t_->write({buf_, n});
    }

    esp_err_t   start() override { return ESP_OK; }
    esp_err_t   stop() override { return ESP_OK; }
    void        on_rx(RxCallback) override {}
    const char* name() const override { return t_->name(); }

private:
    Transport* t_;
    size_t     cap_;
    size_t     len_ = 0;
    uint8_t*   buf_ = nullptr;
};

} // namespace culfw32
