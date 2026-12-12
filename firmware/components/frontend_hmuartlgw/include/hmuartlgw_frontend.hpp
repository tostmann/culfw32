// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Dirk Tostmann

#pragma once

#include "frontend.hpp"
#include "hmuartlgw_frame.hpp"
#include "transport.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <array>
#include <atomic>
#include <initializer_list>
#include <memory>
#include <vector>

namespace culfw32 {

// HMUARTLGW-Emulationsfrontend — spricht das HM-MOD-RPI-PCB UART-Protokoll
// (0xfd-binary) gegen FHEM, debmatic oder andere HMUARTLGW-Hosts. Eigener
// TCP-Port (Default 2325). FHEM-Define: `HMUARTLGW uart://<ip>:<port>`.
//
// Phase 0 + 1: Frame-Layer + OS-Layer Dispatcher byte-genau gegen
// FHEM-Trace 2026-04-28. APP-Layer (HMID, send/recv, peer-table) folgt
// in Phase 2.
class HmuartlgwFrontend final : public Frontend {
public:
    const char* name() const override { return "hmuartlgw"; }
    std::span<const ProtocolId> compatible_protocols() const override;
    void   attach(const FrontendServices& services) override;
    void   bind_transport(std::shared_ptr<Transport> t) override;
    esp_err_t start() override;
    esp_err_t stop()  override;

    void attach_dynamic_transport(std::shared_ptr<Transport> t);
    void detach_dynamic_transport(Transport* t);

    // Module-Identitaet — entscheidet welche Init-Sequenz wir simulieren:
    //  Legacy (0)  = HM-MOD-RPI-PCB: Co_CPU_App-Push, HM_DST_HMSYSTEM-Pfad
    //                — kompatibel mit FHEM, Homegear, alle klassischen
    //                HMUARTLGW-Hosts.
    //  Dual   (1)  = RPI-RF-MOD: DualCoPro_App-Push, HM_DST_COMMON+TRX+HMIP+
    //                LLMAC-Pfad — kompatibel mit debmatic-multimacd,
    //                RaspberryMatic-rfd. Alle HmIP-Aktionen sind Stubs (wir
    //                haben keinen HmIP-Funk), BidCoS funktioniert voll.
    enum class ModuleMode : uint8_t {
        Legacy = 0,
        Dual   = 1,
    };
    // Per-Transport-Mode-Variante: stempelt den Slot mit der angegebenen
    // ModuleMode beim attach. Damit kann CULFW32 zwei TCP-Listener parallel
    // betreiben (Port A = Legacy fuer FHEM, Port B = Dual fuer debmatic) ohne
    // Mode-Umschaltung. Default-Variante (ohne mode) nimmt module_mode_ als
    // Default fuer Backward-Compat (UDP-hbrfeth, USB/UART statisch gebunden).
    void attach_dynamic_transport(std::shared_ptr<Transport> t, ModuleMode mode);

private:
    // Slot-Pool fuer per-Transport-State. 4 war zu eng wenn Static (USB-CDC,
    // UART) + Two-Port-TCP (Legacy/Dual) + UDP (hb-rf-eth) parallel attached
    // sind und alte Slot-Eintraege nicht sofort freigegeben werden (rapid
    // reconnect / detach-Race). Bump auf 8 mit minimalem RAM-Overhead.
    static constexpr size_t kMaxTransports = 8;

    // Host-Mode-Detection per-Transport. Homegear/rfd erwartet andere
    // Init-Sequenz als FHEM (Co_CPU_BL-zuerst-dann-CHANGE_APP-dann-Co_CPU_App
    // vs FHEM-style Co_CPU_App-direkt). Wir starten im AwaitingProbe-Modus
    // und erkennen den Host am ersten Befehl.
    enum class HostMode : uint8_t {
        AwaitingProbe,    // Hello (Co_CPU_BL) gepushed, warten auf Host-Probe
        Fhem,             // OS_GET_APP zuerst empfangen → FHEM-Pfad
        Homegear,         // OS_CHANGE_APP zuerst empfangen → Homegear/rfd-Pfad
        DetectorAwaitBL,  // OS_GET_APP→Co_CPU_App, dann CHANGE_APP empfangen
                          // → wir haben Co_CPU_BL gepusht, warten auf 2.
                          //   CHANGE_APP (debmatic detect_radio_module-Pfad)
        Active,           // Init durch — normale Operation
    };

    struct PerTransport {
        Transport*       owner = nullptr;
        HmuFrameDecoder  decoder;
        HostMode         mode  = HostMode::AwaitingProbe;
        // Pro-Slot Module-Mode (Legacy = HM-MOD-RPI-PCB / Dual = RPI-RF-MOD).
        // Wird beim attach gesetzt — entweder explizit ueber attach_dynamic_transport
        // (Transport, ModuleMode) oder als Default aus module_mode_ kopiert.
        ModuleMode       module = ModuleMode::Legacy;
        // Pending Hello-Push-Timer Handle. Wird beim attach gesetzt (200ms one-shot
        // + Legacy 3s repeat). Beim detach gestoppt+geloescht — sonst feuert das
        // Trampoline gegen das schon freigegebene Transport-Objekt (UAF/ABA bei
        // Memory-Reuse → doppelte Hello-Pushes oder Crash).
        void*            hello_timer = nullptr;
        // true, sobald diese Verbindung einen gueltigen Rahmen geschickt hat
        // (detach_dynamic_transport: nur solche Verbindungen halten die
        // Peer-Tabelle).
        bool             frame_seen = false;
        // true, sobald AskSin fuer diese Verbindung auf Slot 0 stand (claim_radio_()
        // erfolgreich oder Klasse schon aktiv). Bleibt false, wenn die Aktivierung
        // fehlschlug — dann versucht es der naechste Rahmen erneut. Bis 0.2.12
        // war das ein Flag fuer beides, und ein fehlgeschlagener Claim galt als
        // erledigt (Review 0212 N1).
        bool             radio_claimed = false;
    };

    void on_rx_data_(std::span<const uint8_t> bytes, Transport* src);
    void dispatch_(const HmuFrame& req, Transport* src);
    PerTransport* slot_for_(Transport* t);  // mtx_ MUSS vom Caller gehalten sein
    void send_to_(Transport* t, const HmuFrame& f);
    void broadcast_(const HmuFrame& f);
    // Unsolicited "Co_CPU_App"-Push beim Connect. Homegear-HomeMaticBidCoS
    // (`Hm-Mod-Rpi-Pcb.cpp`) wartet passiv 30 s darauf; rfd vermutlich
    // genauso. FHEM dagegen sendet aktiv `OS_GET_APP` und reagiert reaktiv.
    // **Direkter Push beim attach bricht FHEM** (TCP-disconnect-Loop, Bytes
    // treffen FHEM vor seinem Init-Setup) — erste Iteration vom 2026-04-29.
    // Loesung: 200 ms Delay via esp_timer_start_once. FHEM ist dann ready,
    // Homegear/rfd warten ohnehin passiv — beide kompatibel.
    void send_hello_(Transport* t);
    void schedule_hello_(Transport* t);
    static void hello_timer_trampoline_(void* arg);

    // OS-Layer (Phase 1) — alle Antwort-Formate byte-genau gegen FHEM-Trace
    // 2026-04-28 (siehe Memory hmuartlgw_protocol_spec.md).
    HmuFrame build_os_response_(const HmuFrame& req);
    // APP-Layer (Phase 2): APP_SEND → AskSinRF::tx, GET_HMID/SET_HMID; im
    // Legacy-Modus zusaetzlich ADD_PEER/REMOVE_PEER mit Peer-Tabelle.
    // src: der Transport, von dem die Anfrage kommt (fuer Sendeauftraege).
    HmuFrame build_app_response_(const HmuFrame& req, ModuleMode mod, Transport* src = nullptr);
    // legacy_src != nullptr: Legacy-Klient; ein Rahmen mit Quittungswunsch
    // wird dann zum Sendeauftrag (siehe SendJob) und die Antwort kommt spaeter
    // -- zurueck kommt ein Rahmen ohne Nutzlast ("noch keine Antwort").
    HmuFrame handle_app_send_(const HmuFrame& req, Transport* legacy_src = nullptr);
    // Slot 0 auf AskSin, falls ein anderer Frontend umgeschaltet hat.
    void     ensure_asksin_();

    // Sendeauftrag (Legacy, APP_SEND mit Quittungswunsch an eine Adresse
    // ungleich 000000). FHEM (00_HMUARTLGW.pm) kennt als Antwort darauf `04 03
    // <info> <rssi> <Antwort>` (ACK_WITH_RESPONSE, derselbe Auswertepfad wie
    // `05`) und `04 04` (ACK_EUNKNOWN, geloggt als "no response?"); so antwortet
    // der Stick jetzt, wenn das Geraet geantwortet hat bzw. nicht. Bis 0.2.7 kam
    // sofort `04 01`, und blieb die Antwort aus, wiederholte niemand: CUL_HM
    // wartet bei Weck- und Lazy-Config-Geraeten dann auf deren naechstes
    // Aufwachen (Mitschnitt 01.11.2026, HM-SEC-SC-2 und HM-SEN-MDIR-SM). Jetzt
    // sendet der Sende-Task, wartet und wiederholt hoechstens kMaxRetries Mal
    // (Burst-Rahmen gar nicht), jeweils kRetryAfterUs nach dem Rahmenstart der
    // letzten Sendung (124 ms Antwortzeit + 128 ms); nach der letzten wartet er
    // bis kLastWaitUs, langsame Geraete brauchten fuer eine Liste bis ~470 ms.
    // Nach kJobDeadlineUs wird nicht mehr wiederholt und ein noch nicht
    // gesendeter Auftrag mit `04 06` (CSMA/CA) beendet; eine laufende Sendung
    // und das Antwortfenster danach kommen noch dazu, im Regelfall unter ~6 s,
    // im Extremfall bis ~9 s (mit Halten). FHEM sendet nach 10 s (SEND_TIMEOUT) selbst neu
    // und verwirft ein spaeteres `04` als "delayed ACK" samt Antwort (Review
    // 0208 F2, 0208b B1/B2). Ein neues OS_GET_APP/OS_CHANGE_APP des
    // Auftraggebers (FHEM-Init) verwirft den Auftrag. Die Antwort erkennt der
    // RX-Pfad (on_asksin_rx_) an Zaehler, Absender und Ziel und schickt sie dem
    // Auftraggeber als `04 03` statt als `05`. Grenze: Geraete zaehlen bei
    // mehrteiligen Antworten selbst hoch (HM-TC-IT-WM-W-EU: Teil 2 traegt
    // Zaehler + 1). CUL_HM zaehlt je Nachricht +1, bei Listen-Anfragen +16
    // (10_CUL_HM.pm CUL_HM_SndCmd). Traegt FHEMs naechste Anfrage den Zaehler
    // von Teil 2 und kommt vor ihm, gilt Teil 2 als Antwort und die echte
    // Antwort kommt als `05` -- jeder Rahmen erreicht FHEM trotzdem genau
    // einmal. FHEM sendet nach einem Rahmen mit Quittungswunsch erst ab
    // nextSend wieder an dasselbe Geraet (00_HMUARTLGW.pm Rev. 25203,
    // 1454-1467: 0,3 s nach dem Empfang abzueglich Roundtrip, bei einer
    // Repeater-Kopie 44 ms weniger; ein frueherer Wert eines anderen IO bleibt
    // stehen), Teil 2 lag am 01.11. davor, am 11.12. ging die naechste Anfrage
    // 224 ms nach dem Start von Teil 1 auf die Luft. Der Stick haelt sie
    // seither bis nach dem letzten Teil (Absatz zu mehrteiligen Antworten unten).
    //
    // Sendet das Ziel selbst, waehrend der Auftrag laeuft (es wiederholt einen
    // Rahmen, dessen Quittung es nicht bekam), hoert es nicht auf den Auftrag:
    // es wartet auf seine Quittung. Quittiert auto_ack_() einen Rahmen des
    // Ziels, sendet der Auftrag deshalb kResendAfterAckUs nach dieser Quittung
    // noch einmal, hoechstens kMaxExtraSends Mal je Auftrag und nur vor
    // kJobDeadlineUs (nicht bei Burst-Rahmen). Gehalten (kein Versuch an das
    // Geraet) wird, solange eine Quittung an es aussteht -- vom Empfang seines
    // Rahmens bis zur Quittung -- und nach einer verworfenen Quittung (Frist
    // kAutoAckLateMs, etwa wegen eines fremden Bursts) bis kHoldAfterDropUs:
    // seine Wiederholung kommt sicher, und die Versuche dazwischen hoert es
    // ohnehin nicht. Die Quittung der Wiederholung hebt das Halten auf; ueber die
    // Frist des Auftrags hinaus wird nie gehalten. Anlass: COC-Mitschnitt
    // 06.11.2026 (HM-SEN-MDIR-SM, CUL32 als IO): Burst des CUBe ab T+76,
    // Quittung auf die Antwort T verworfen, die naechste Anfrage dreimal
    // (T+472/732/992) ins Leere, die Wiederholung des Melders erst T+1084
    // quittiert, danach kein Versuch mehr -- "1 CMDs_pending".
    //
    // Mehrteilige Antworten (Typ 10, Untertyp 01/02/03: Peerliste und
    // Registerlisten): jeder Teil ausser dem letzten traegt den Quittungswunsch,
    // und den naechsten Teil sendet das Geraet kurz nach unserer Quittung. Nach der
    // Quittung eines solchen Teils gibt es deshalb keine Zusatzsendung; Auftraege
    // an das Geraet werden bis zu seinem naechsten Rahmen an den Stick gehalten,
    // laengstens kPartWaitUs ab dem Start der Quittung. Ist dieser Rahmen wieder
    // ein solcher Teil, gilt das Halten wie oben bis zu seiner Quittung und danach
    // von neuem; ein anderer Rahmen mit Quittungswunsch beendet das Warten mit
    // seiner Quittung (Zusatzsendung wie oben). Ohne Quittungswunsch (der letzte
    // Teil) gehen Auftraege kResendAfterAckUs nach seinem Start hinaus, ein schon
    // gesendeter als Zusatzsendung. Rahmen des Geraets an Dritte oder an alle
    // aendern nichts (Review 0230 N1), ausser einem Weckrahmen an alle von einem
    // Peer mit Wakeup-Byte (Halten aus wake_reply_()). Kommt bis kPartWaitUs kein
    // Rahmen, geht ein gehaltener Auftrag (auch eine offene Wiederholung) hinaus;
    // ein schon dreimal gesendeter endet ohne Zusatzsendung mit `04 04`, CUL_HM
    // wiederholt dann je nach msgRepeat (10_CUL_HM.pm Rev. 26934, Z. 8556; Review
    // 0230 N2: Geraet mit Quittungswunsch auch am letzten Teil oder verlorener
    // Schlussteil). Untertyp 04/05 (ParamChange) siehe auto_ack_().
    // Anlass: Nutzermitschnitt 11.12.2026
    // (HM-CC-RT-DN, getConfig, CUL32 als IO, tsculfw mithoerend): die
    // Peerlisten-Anfrage ging 104 ms nach unserer Quittung auf Teil 1 der
    // List0 hinaus, der Thermostat wiederholte Teil 1 statt Teil 2 zu senden,
    // die Zusatzsendung 128 ms nach der zweiten Quittung lag auf dem Platz von
    // Teil 2, und Teil 2 kam nie. tsculfw sendet die naechste Anfrage erst 124 ms
    // nach dem letzten Teil (im selben Mitschnitt).
    //
    // Ebenso gehalten wird nach einem Weckrahmen oder einer Auftragsantwort mit
    // Weck-Flag (Review 0229b M1), auf die wake_reply_() mit A112 antwortet: ab
    // dem Empfang des Rahmens, noch bevor ihn ein Host bekommt, bis
    // kResendAfterAckUs nach dem Start der Quittung des Geraets auf das A112.
    // Das gilt auch fuer einen Auftrag, der erst nach der Quittung ankommt; ueber
    // eine Legacy-Verbindung ist das der Regelfall, der Host bekommt den
    // Weckrahmen dort erst mit ihr (siehe WakePending). Ohne Quittung endet das
    // Halten kWakeAckWaitUs nach dem Start des A112, entfaellt das A112, sofort.
    // Anders nach der Selbstquittung auf einen gewoehnlichen Rahmen
    // (note_ack_sent_): ein Auftrag, der danach ankommt, geht sofort hinaus,
    // ausser nach einem Teil einer mehrteiligen Antwort (siehe oben).
    struct SendJob {
        bool       active = false;
        uint32_t   gen    = 0;          // zaehlt je Auftrag hoch
        Transport* owner  = nullptr;
        uint8_t    hmu_cnt = 0;         // Zaehler der HMU-Anfrage, FHEM ordnet `04` daran zu
        uint8_t    cnt     = 0;         // BidCoS-Zaehler
        uint8_t    src[3]{};
        uint8_t    dst[3]{};
        uint8_t    msg[64]{};           // [0] = Laenge, [1..] = Klartext ab Zaehler
        uint32_t   t_start = 0;         // Annahme (esp_timer, untere 32 Bit)
        uint32_t   resend_at_us = 0;    // naechste Sendung ab hier (0 = keine): auto_ack_(), note_wake_acked_()
        // Start der letzten Sendung (0 = noch keine), fuer note_wake_acked_() und
        // die Antwortpruefung in on_asksin_rx_(). Gesetzt erst nach der Rueckkehr
        // von tx(): bei kurzen Rahmen 20..30 ms nach dem Start (30 ms Wartezeit im
        // 10-ms-Tick), bei laengeren entsprechend spaeter. Eine Antwort ist
        // fruehestens rund 17 ms nach dem Ende dieses Rahmens fertig empfangen; im
        // Bench begann die Quittung der Referenz einmal 23 ms nach dem Start
        // (fertig nach rund 47 ms), beim HM-CC-RT-DN ueber 100 ms danach (Review
        // 0229 N3, 0229b N4). Kommt eine Antwort doch davor, geht sie als `05`
        // hinaus und der Auftrag wird wiederholt.
        uint32_t   sent_at_us   = 0;
    };
    static constexpr uint32_t kJobDeadlineUs  = 5'000'000;
    static constexpr uint32_t kRetryLockMs    = 300;   // Slot-Sperre fuer Wiederholungen
    static constexpr uint32_t kRetryAfterUs = 252'000;
    static constexpr uint32_t kLastWaitUs   = 500'000;
    static constexpr int      kMaxRetries   = 2;
    // Zusatzsendung nach einer Quittung an das Ziel: 124 ms nach deren Start,
    // wie tsculfw seine naechste Anfrage nach der eigenen Quittung sendet; im
    // COC-Mitschnitt vom 06.11. beantwortete der HM-SEN-MDIR-SM so jede Anfrage
    // (z. B. 17:37, Quittung 95 bei 08649320, Anfrage 96 bei 08649444, Antwort
    // bei 08649568). Eine Anfrage 28 ms nach unserer Quittung beantwortete er
    // einmal (17:23, 07812800/07812828/07812952) -- dafuer gibt es nur diesen
    // einen Beleg, deshalb die 124 ms. Nach der Quittung eines Geraets auf ein
    // A112 sendete tsculfw den Befehl ebenso 124 ms spaeter (Mitschnitt
    // 10.12.2026, HM-CC-RT-DN).
    static constexpr int      kMaxExtraSends    = 2;
    static constexpr uint32_t kResendAfterAckUs = 124'000;
    // Halten nach verworfener Quittung. Der HM-SEN-MDIR-SM wiederholte in den
    // Mitschnitten vom 06.11. nach 384 und 760 ms (Zaehler FF) bzw. 680 ms
    // (nach einem fremden Burst), der HM-TC-IT-WM-W-EU nach ~210 ms.
    static constexpr uint32_t kHoldAfterDropUs  = 1'000'000;
    // Halten, solange eine Quittung aussteht: bis zu deren Frist kAutoAckLateMs
    // (200 ms ab Rahmenstart) plus 50 ms Reserve (static_assert bei kAutoAckLateMs).
    static constexpr uint32_t kHoldPendingUs    = 250'000;
    // Halten nach der Quittung auf einen Teil einer mehrteiligen Antwort, bis
    // der naechste Rahmen des Geraets an den Stick kommt (siehe SendJob). Der HM-CC-RT-DN
    // sendete den naechsten Teil im Nutzermitschnitt vom 11.12.2026 132..136 ms
    // nach dem Start unserer Quittung, ebenso die Wiederholung eines Teils
    // (256 ms nach dessen Start). Sendet ein Geraet auch den letzten Teil mit
    // Quittungswunsch, geht ein Auftrag, der bei der Quittung schon wartet,
    // kPartWaitUs statt kResendAfterAckUs nach ihr hinaus, einer, der danach
    // ankommt, ebenfalls erst dann statt sofort (Review 0230 N5); zu einem
    // schon gesendeten siehe SendJob.
    static constexpr uint32_t kPartWaitUs       = 300'000;
    SendJob           job_{};
    SemaphoreHandle_t job_mtx_   = nullptr;   // Reihenfolge: mtx_ -> job_mtx_
    void*             send_task_ = nullptr;
    // Halteplaetze je Geraet (job_mtx_). Belegt wird der Platz desselben
    // Geraets, sonst ein freier, sonst der zuerst ablaufende.
    struct Hold {
        bool     used = false;
        // Gehalten bis zum naechsten Rahmen des Geraets an den Stick (Teil
        // einer mehrteiligen Antwort quittiert), siehe note_part_end_().
        bool     part = false;
        uint8_t  id[3]{};
        uint32_t until_us = 0;      // esp_timer, untere 32 Bit
    };
    static constexpr size_t kHolds = 4;
    Hold              holds_[kHolds]{};
    // Alle: job_mtx_ MUSS gehalten sein. hold_left_ gibt die Restzeit in
    // µs (0 = nicht halten) und raeumt abgelaufene Plaetze; eine Restzeit ueber
    // kHoldAfterDropUs gilt als Ueberlauf des 32-Bit-Zaehlers und wird
    // ebenfalls geraeumt (Review 0210 D1: nach 35,8 min kippte die Differenz).
    // hold_set_ behaelt eine laengere gueltige Haltezeit und nimmt das Warten
    // auf den naechsten Teil zurueck (das Geraet hat inzwischen gesendet);
    // hold_put_ setzt die Haltezeit genau so, auch kuerzer.
    void        hold_set_(const uint8_t* id, uint32_t until_us);
    void        hold_put_(const uint8_t* id, uint32_t until_us, bool part);
    void        hold_clear_(const uint8_t* id);
    uint32_t    hold_left_(const uint8_t* id);
    static_assert(kPartWaitUs <= kHoldAfterDropUs, "hold_left_ raeumte das Halten sonst als Ueberlauf");
    static void send_task_trampoline_(void* arg);
    void        send_task_loop_();
    // Auftrag gen mit `04 <ack...>` abschliessen, falls er noch offen ist.
    void        finish_job_(uint32_t gen, std::initializer_list<uint8_t> ack);
    // Aus auto_ack_(): Quittung an id steht aus (Rahmenstart air_start_us),
    // entfallen bzw. gesendet (Start sent_at_us). part: der quittierte Rahmen
    // ist ein Teil einer mehrteiligen Antwort (siehe SendJob).
    void        note_ack_pending_(const uint8_t* id, uint32_t air_start_us);
    void        note_ack_dropped_(const uint8_t* id);
    void        note_ack_sent_(const uint8_t* id, uint32_t sent_at_us, bool part);
    // Aus on_asksin_rx_(): Rahmen ohne Quittungswunsch von id an den Stick (Start des
    // Originals orig_start_us). Wartet ein Auftrag an id auf den naechsten Teil,
    // geht er kResendAfterAckUs nach diesem Start hinaus.
    void        note_part_end_(const uint8_t* id, uint32_t orig_start_us);
    // Weckrahmen eines Geraets, auf den es ein A112 bekommt, wie ihn die
    // Legacy-Verbindungen spaeter bekommen (siehe WakePending).
    struct WakeFrame {
        uint8_t len        = 0;     // Byte in data, 0 = keiner
        uint8_t rssi       = 0;     // hmu_rssi()
        uint8_t copy_flags = 0;     // Repeater-Kopie dazu (ihr Flag-Byte, 0 = keine),
        uint8_t copy_rssi  = 0;     // folgt dem Original mit Status 0x00
        uint8_t data[64]{};         // Klartext ab Zaehler
    };
    // Aus on_asksin_rx_(), bevor ein Host den Rahmen bekommt: Weckrahmen (oder
    // Auftragsantwort mit Weck-Flag), auf den wake_reply_() antworten wird.
    // Haelt die Auftraege an das Geraet und merkt sich mit report den Rahmen
    // fuer die Legacy-Verbindungen. wake_hold_copy_() legt die Repeater-Kopie
    // dazu; false, wenn ihr Original nicht (mehr) gehalten wird.
    void        wake_hold_(const struct AskSinFrame& af, uint32_t orig_start_us, bool report);
    bool        wake_hold_copy_(const struct AskSinFrame& af);
    // Aus wake_reply_(): A112 an id (Zaehler cnt, Absender own) gesendet (Start
    // sent_at_us) bzw. entfallen. Aus on_asksin_rx_(): ist Rahmen m (Start
    // ack_start_us) die Quittung des Geraets auf das offene A112, gibt
    // note_wake_acked_() beim ersten Mal den Auftrag an das Geraet und den
    // gehaltenen Weckrahmen (held) frei und liefert true, danach nur noch fuer
    // deren Repeater-Kopie (0x40, bis
    // kCopyWindowUs): eine spaetere Quittung mit demselben Zaehler kann die
    // Antwort auf einen Auftrag mit diesem Zaehler sein. Ist ein solcher
    // Auftrag seit dem A112 schon gesendet (SendJob::sent_at_us), gehoert jede
    // Quittung ab dieser Sendung ihm, auch wenn die aufs A112 fehlte. Ein A112
    // ohne Quittung verfaellt mit der ersten Quittung nach kWakeAckMatchUs.
    void        note_wake_sent_(const uint8_t* id, uint8_t cnt, const uint8_t* own,
                                uint32_t sent_at_us);
    void        note_wake_dropped_(const uint8_t* id);
    bool        note_wake_acked_(const uint8_t* m, uint32_t ack_start_us, WakeFrame& held);
    // Offenes A112 an ein Geraet, je Geraet ein Platz (job_mtx_), dazu der
    // Weckrahmen, auf den es antwortet. Die Legacy-Verbindungen bekommen ihn
    // erst mit der Quittung des Geraets auf das A112, mit Status 0x10, und
    // diese Quittung gar nicht. So verhaelt sich ein HM-MOD-RPI-PCB mit
    // Firmware 1.4.1 in einem Mitschnitt im FHEM-Forum (Thema 54511, 14.07.2016,
    // 22:36:58 und 22:42:01, Weckrahmen eines HM-CC-TC, zwei weitere IOs hoeren
    // mit): A112 des Moduls 121..123 ms nach dem Weckrahmen, Quittung des
    // Geraets 129..130 ms nach dem A112, dann erst der Weckrahmen als `05 10`;
    // die Quittung melden nur die beiden anderen IOs. Homegear erzeugt sie sich
    // bei Status 0x10 deshalb selbst (Hm-Mod-Rpi-Pcb.cpp). 0.2.29 und 0.2.30
    // meldeten den Weckrahmen sofort und die Quittung als eigenen Rahmen, beide
    // mit Status 0x00 (Nutzerbericht 12.12.2026). Bleibt die Quittung aus, geht
    // der Weckrahmen kWakeAckWaitUs nach dem Start des A112 mit 0x00 hinaus (aus
    // dem Sende-Task, eine laufende Sendung verzoegert ihn), entfaellt das A112
    // oder sendet das Geraet vorher etwas anderes, sofort; was das Modul in
    // diesen Faellen meldet, ist nicht bekannt. Nicht
    // gehalten wird eine Auftragsantwort mit Weck-Flag, der Auftraggeber wartet
    // auf sie. Dual-Verbindungen bekommen jeden Rahmen sofort, auch die
    // Quittung.
    struct WakePending {
        bool      active = false;   // A112 gesendet, Quittung wird zugeordnet
        bool      acked  = false;   // Quittung schon gesehen, Auftrag freigegeben
        uint8_t   id[3]{};          // Geraet
        uint8_t   own[3]{};         // Absender des A112 (eigene HMID)
        uint8_t   cnt = 0;          // Zaehler des Weckrahmens und des A112
        uint32_t  sent_at_us = 0;   // Start des A112 (esp_timer, untere 32 Bit)
        uint32_t  acked_at_us = 0;  // Start der ersten Quittung darauf
        WakeFrame held{};           // den Legacy-Verbindungen noch nicht gemeldet
    };
    static constexpr size_t kWakes = 4;
    WakePending wakes_[kWakes]{};
    // Alle drei: job_mtx_ MUSS gehalten sein. wake_find_: Platz des Geraets oder
    // nullptr. wake_slot_: Platz fuer einen neuen Weckrahmen von id -- der
    // eigene, sonst ein freier, sonst der mit dem aeltesten A112; haelt er noch
    // einen Rahmen, meldet ihn der Aufrufer. wake_ack_match_: true = m (Start
    // start_us) ist die Quittung auf das A112 in w: Typ 02, gleicher Zaehler,
    // vom Geraet an den Absender des A112, hoechstens kWakeAckMatchUs nach
    // dessen Start.
    WakePending* wake_find_(const uint8_t* id);
    WakePending& wake_slot_(const uint8_t* id);
    static bool  wake_ack_match_(const WakePending& w, const uint8_t* m, uint32_t start_us);
    // report_wake_: gehaltenen Weckrahmen (und seine Kopie) an die Legacy-
    // Verbindungen schreiben. wake_flush_: den von id, falls noch einer gehalten
    // wird, mit Status 0x00. Beide nehmen Sperren selbst, weder job_mtx_ noch
    // mtx_ darf gehalten sein.
    void         report_wake_(const WakeFrame& f, uint8_t status);
    void         wake_flush_(const uint8_t* id);
    // Sende-Task: gehaltene Weckrahmen ohne Quittung melden, sobald
    // kWakeAckWaitUs um ist. send_task_wait_ wartet hoechstens ticks auf eine
    // Meldung, aber nicht ueber die naechste dieser Fristen hinaus.
    void         send_task_wait_(TickType_t ticks);
    TickType_t   wake_due_ticks_();
    void         wake_expire_();
    // Auftraege an das Geraet bis zu seiner Quittung auf das A112 halten,
    // laengstens so lange ab dessen Start, den Weckrahmen fuer die
    // Legacy-Verbindungen ebenso. Im tsculfw-Mitschnitt vom 10.12.2026
    // quittierte ein HM-CC-RT-DN 128 ms nach dem Start des A112; Reserve wie
    // bei kHoldPendingUs. Eine spaetere Quittung zaehlt bis kWakeAckMatchUs
    // noch (dann als Zusatzsendung des Auftrags).
    static constexpr uint32_t kWakeAckWaitUs  = 250'000;
    static constexpr uint32_t kWakeAckMatchUs = 1'000'000;
    static_assert(kWakeAckMatchUs > kWakeAckWaitUs, "Zuordnung muss das Halten abdecken");
    static_assert(kWakeAckWaitUs <= kHoldAfterDropUs, "hold_left_ raeumte das Halten sonst als Ueberlauf");

    // Ein echtes Modul empfaengt immer BidCoS. Ist Slot 0 frei (nach dem Boot:
    // start() aktiviert nichts mehr) oder steht er auf einer anderen Klasse
    // (z. B. `X21` ueber den culfw-Port), schaltet der erste gueltige Rahmen
    // einer HMU-Verbindung auf AskSin. mtx_ gehalten. true, wenn AskSin danach
    // aktiv ist; false, wenn die Aktivierung fehlschlug (etwa Slot-Sperre
    // laenger als 3 s belegt) — der Aufrufer wiederholt dann beim naechsten
    // Rahmen.
    bool claim_radio_();

    // Peer-Tabelle des HM-MOD-RPI-PCB (Legacy). FHEM verwirft seine eigene
    // Quittung an jedes Geraet, das es dort eingetragen hat (00_HMUARTLGW.pm:
    // "Acks are generally send by HMUARTLGW autonomously") — das Modul muss
    // fuer diese Geraete selbst quittieren. Im Dual-Modus quittiert multimacd
    // selbst; dort wird nichts eingetragen. Leer, sobald keine Legacy-
    // Verbindung mehr besteht (FHEM traegt nach jedem Init alles neu ein).
    // 256 * 4 Byte. Ein volles Modul meldet "nicht eingetragen", und FHEM
    // loggt dann dieselbe "aesKey"-Meldung wie bei einer falschen Antwort.
    static constexpr size_t kMaxPeers = 256;
    struct Peer {
        uint8_t id[3];
        // ADD_PEER Byte 5 ("Wakeup?", 00_HMUARTLGW.pm UpdatePeerReq). FHEM
        // setzt es fuer Weck- und Lazy-Config-Geraete, solange Befehle fuer
        // sie anstehen (10_CUL_HM.pm hmInitMsgUpdt: flgs |= 0x02, dann
        // "init:" -> neues ADD_PEER), und nimmt es danach zurueck. Solange es
        // steht, quittiert das Modul einen Weckrahmen (Flag 0x02) dieses
        // Geraets mit dem Wach-Bit (Flag 0x81), damit es auf die Befehle
        // wartet; alle anderen Quittungen bleiben 0x80 — siehe auto_ack_().
        // Einen Weckrahmen ohne Quittungswunsch beantwortet es mit A112 —
        // siehe wake_reply_().
        bool    wakeup;
    };
    int      peer_index_(const uint8_t* id) const;     // peer_mtx_ MUSS gehalten sein; -1 = unbekannt
    bool     peer_add_(const uint8_t* id, bool wakeup); // dito; aktualisiert wakeup bei bekanntem Peer
    void     peer_remove_(const uint8_t* id);           // dito
    HmuFrame build_peer_reply_(const HmuFrame& req, bool added) const;
    // Rahmen an die eigene HMID mit Quittungswunsch von einem eingetragenen
    // Peer quittieren: die Quittung beginnt (nominell) kAutoAckStartUs nach dem
    // Start des Rahmens (air_start_us; bei einer Repeater-Kopie ohne gehoertes
    // Original: des zurueckgerechneten Originals). Ist sie kAutoAckLateMs nach
    // diesem Start nicht gesendet (Wartezeit an der Slot-Sperre oder belegter
    // Kanal im CCA), entfaellt sie. Eine Kopie eines schon behandelten
    // Rahmens bleibt ohne Quittung.
    // Laeuft im AskSin-RX-Task, ohne mtx_, nach der Weitergabe an die Hosts.
    static constexpr uint32_t kAutoAckStartUs = 124'000;
    static constexpr uint32_t kAutoAckLateMs  = 200;
    static_assert(kHoldPendingUs >= kAutoAckLateMs * 1000u, "Halten muss die Quittungsfrist abdecken");
    void     auto_ack_(const struct AskSinFrame& af, uint32_t air_start_us);
    // Weckrahmen ohne Quittungswunsch (Flag 0x02 ohne 0x20, etwa der
    // Statusrahmen `8610` eines HM-CC-RT-DN) von einem Peer mit
    // gesetztem Wakeup-Byte mit `A112` ("Daten fuer dich, bleib wach")
    // beantworten. FHEM sendet A112 bei HMLAN und HMUARTLGW nicht selbst
    // (10_CUL_HM.pm Rev. 26934, 3803 ff.: "HMLAN and HMUARTLGW does it
    // automatically"; 1580-1582: HMLAN sendet A112, wenn das Wakeup-Bit steht;
    // 00_HMUARTLGW.pm Rev. 25203, 1674: "it's automatically generated by the
    // device"), sondern schickt den wartenden Befehl gleich nach dem
    // Weckrahmen. Bis 0.2.28 sendete der Stick kein A112, der Befehl
    // ging sofort hinaus, und der Thermostat nahm ihn nicht an (Nutzerbericht
    // 10.12.2026). Ablauf wie tsculfw im Mitschnitt desselben Nutzers: A112
    // mit dem Zaehler des Weckrahmens und Flag A1, kAutoAckStartUs nach dessen
    // Start; der Auftrag an das Geraet wartet auf dessen Quittung und geht
    // kResendAfterAckUs nach ihr hinaus. Ein HM-MOD-RPI-PCB sendet das A112
    // ebenso, mit einem eigenen Zaehler (Mitschnitt siehe WakePending).
    // wake_check_() entscheidet, ob af ein solcher Weckrahmen ist: New, oder
    // Copy fuer die Repeater-Kopie eines schon behandelten; orig_start_us ist
    // der Start des Originals. Je Rahmen nur einmal aufrufen, es traegt ihn als
    // behandelt ein. wake_reply_() sendet das A112 auf einen New; vorher
    // wake_hold_(). Beide laufen im AskSin-RX-Task wie auto_ack_().
    enum class WakeKind : uint8_t { None, New, Copy };
    WakeKind wake_check_(const struct AskSinFrame& af, uint32_t air_start_us, uint32_t& orig_start_us);
    void     wake_reply_(const struct AskSinFrame& af, uint32_t orig_start_us);

    // Repeater-Kopien (Flag 0x40). Ein BidCoS-Repeater sendet einen Rahmen mit
    // RPTEN (0x80) noch einmal, mit 0x40 und sonst gleich, 44 ms nach dem Start
    // des Originals: FHEM 00_HMUARTLGW.pm Rev. 25203, Z. 1457 (`$wait -= 0.044
    // if ($flgh & (1 << 6)); # received from Repeater`), tsculfw-Mitschnitte
    // eines Nutzers vom 14.11.2026 (40..48 ms Start zu Start bei den Laengen
    // 0x0A..0x1A, 4-ms-Raster).
    static constexpr uint32_t kRepeaterDelayUs = 44'000;
    // So lange nach dem Original gehoert eine Kopie mit gleichem Inhalt zu
    // diesem. Die Wiederholung eines Geraets kommt erst nach seinem
    // Quittungsfenster (HM-TC-IT-WM-W-EU nach ~210 ms), ihre Kopie also
    // fruehestens ~250 ms nach dem Original und wird wieder quittiert.
    static constexpr uint32_t kCopyWindowUs = 150'000;
    static_assert(kCopyWindowUs > kRepeaterDelayUs, "Fenster muss die Repeater-Verzoegerung abdecken");
    // Zuletzt behandelte Rahmen mit Quittungswunsch, nur unter peer_mtx_.
    // key = frame_key_() ueber den Rahmen ohne Flag-Byte; start_us = Start des
    // Originals (esp_timer, untere 32 Bit; bei reiner Kopie zurueckgerechnet);
    // noted_us = esp_timer (64 Bit) beim Eintragen, < 0 = frei. Ein Eintrag
    // gilt kAckSeenTtlUs lang, so kippt kein 32-Bit-Abstand (Review 0210 D1).
    struct AckSeen {
        uint32_t key      = 0;
        uint32_t start_us = 0;
        int64_t  noted_us = -1;
    };
    static constexpr size_t  kAckSeen      = 8;
    static constexpr int64_t kAckSeenTtlUs = 1'000'000;
    AckSeen ack_seen_[kAckSeen]{};
    size_t  ack_seen_next_ = 0;
    static uint32_t frame_key_(const struct AskSinFrame& af);
    // peer_mtx_ MUSS gehalten sein. true = die Kopie (copy_start_us = ihr
    // eigener Start) gehoert zu einem schon behandelten Rahmen.
    bool ack_seen_copy_(uint32_t key, uint32_t copy_start_us) const;
    // peer_mtx_ MUSS gehalten sein. Traegt einen behandelten Rahmen ein bzw.
    // datiert denselben Rahmen (Wiederholung des Geraets) neu.
    void ack_seen_note_(uint32_t key, uint32_t orig_start_us);

    // RX-Subscription auf AskSinRF — wrappt RxEvent als APP_RECV Frame und
    // broadcastet an alle aktuellen HMUARTLGW-Transports.
    void on_asksin_rx_(const struct RxEvent& ev);

    std::vector<std::shared_ptr<Transport>> transports_;
    std::array<PerTransport, kMaxTransports> per_transport_{};
    SemaphoreHandle_t mtx_ = nullptr;

    // Eigene Sperre fuer Peer-Tabelle, hmid_-Schreiben und ack_seen_: der
    // RX-Task fragt sie je Rahmen ab und soll nicht an mtx_ warten, den
    // on_rx_data_ ueber eine ganze Sendung haelt. Reihenfolge: mtx_ -> peer_mtx_.
    SemaphoreHandle_t peer_mtx_ = nullptr;
    std::array<Peer, kMaxPeers> peers_{};
    size_t peer_count_ = 0;

    FrontendServices services_{};
    bool started_ = false;

    // 3-Byte HMID, persistiert in EE_HM_ID. Default = leer/0xFFFFFF.
    uint8_t hmid_[3] = {0xCA, 0xFE, 0x42};
    // 10-Byte ASCII Serial. Bei Init via attach() aus MAC abgeleitet.
    // Buffer 12 = 10 Wire-Chars + NUL + 1 (snprintf in attach() schreibt
    // "CUL%02X%02X%02X%02X" = 11 chars + NUL; Wire-Loop liest nur die ersten
    // 10, byte-genau gegen echte HM-MOD-RPI-PCB verifiziert).
    char    serial_[12] = "CULFW32001";
    // Firmware-Version-Triplet. Wir reporten 1.4.1 damit FHEM kein
    // "(outdated)" zeigt (Floor laut Source: < 0x010401 → outdated).
    uint8_t fw_major_ = 0x01;
    uint8_t fw_minor_ = 0x04;
    uint8_t fw_patch_ = 0x01;

    // Counter fuer ungefragte APP_RECV-Frames, wraparound bei 0xFF -> 0x00.
    // Startet bei 0 (verifiziert 2026-04-30 gegen echte HM-MOD-RPI-PCB am
    // Pi5-Header). Je Modus einer, gezaehlt wird nur, was hinausgeht: am echten
    // Modul steigt er auch nach einem Weckrahmen mit Status 0x10 um genau 1, die
    // nicht gemeldete Quittung hinterlaesst keine Luecke (Homegear-Mitschnitte
    // von 2018, Firmware 1.4.1). Atomar, weil auch der Sende-Task meldet
    // (report_wake_()).
    std::atomic<uint32_t> rx_cnt_legacy_{0};
    std::atomic<uint32_t> rx_cnt_dual_{0};
    // AskSin-CNT-Counter fuer LLMAC SEND (Mode-1). Multimacd liefert keinen
    // CNT in dst=0x03 cmd=0x06 — die echte DualCoPro-Firmware inkrementiert
    // intern. Wir tun's auch.
    uint8_t llmac_tx_cnt_ = 0;

public:
    // Module-Identitaet — entscheidet welche Init-Sequenz wir simulieren:
    //  Legacy (0)  = HM-MOD-RPI-PCB: Co_CPU_App-Push, HM_DST_HMSYSTEM-Pfad
    //                — kompatibel mit FHEM, Homegear, alle klassischen
    //                HMUARTLGW-Hosts.
    //  Dual   (1)  = RPI-RF-MOD: DualCoPro_App-Push, HM_DST_COMMON+TRX+HMIP+
    //                LLMAC-Pfad — kompatibel mit debmatic-multimacd,
    //                RaspberryMatic-rfd. Alle HmIP-Aktionen sind Stubs (wir
    //                haben keinen HmIP-Funk), BidCoS funktioniert voll.
    void  set_module_mode(ModuleMode m);
    ModuleMode module_mode() const { return module_mode_; }

private:
    // Default-Mode fuer Transports die ohne explizite Mode-Angabe attached
    // werden (UDP hbrfeth, USB-CDC, UART). Mit dem 2-Port-Refactor wird das
    // im Default Dual gesetzt vom main.cpp (UDP hbrfeth ist immer debmatic),
    // alte EE-Default-Logik bleibt fuer UART/USB-CDC erhalten.
    ModuleMode module_mode_ = ModuleMode::Legacy;
    // Helper: bauen die format-Identifier-Pushs (Co_CPU_BL/App vs.
    // DualCoPro_App auf HM_DST_COMMON je nach mode).
    HmuFrame   build_app_push_(uint8_t cnt, ModuleMode mode) const;
    HmuFrame   build_bl_push_(uint8_t cnt, ModuleMode mode) const;
    // DualCoPro-Mode-Replies — alle Probes byte-genau pivccu detect_radio_module
    // radiomoduledetector.cpp:138-326. Werden nur in Dual-Mode aufgerufen;
    // Legacy-Mode ignoriert die HM_DST_COMMON/TRX/HMIP/LLMAC-Probes wie bisher.
    HmuFrame   build_common_response_(const HmuFrame& req, ModuleMode mode);
    HmuFrame   build_trx_response_(const HmuFrame& req);
    HmuFrame   build_hmip_response_(const HmuFrame& req);
    HmuFrame   build_llmac_response_(const HmuFrame& req);
    // SGTIN: 12 bytes. Wir generieren statisch aus MAC + HMID, damit es ueber
    // Reboots stabil bleibt. Pattern: `3014F711<MAC4..5><HMID0..2>` (3014=eq-3
    // company-prefix; F711=class HM-MOD; sieht legitim aus fuer Detector).
    void       fill_sgtin_(uint8_t* sgtin12) const;
};

} // namespace culfw32
