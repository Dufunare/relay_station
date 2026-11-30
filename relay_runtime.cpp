#include "relay_runtime.h"

#include <QJsonArray>
#include <QJsonDocument>
#include <QNetworkProxy>
#include <QRegularExpression>
#include <QUuid>

#include <algorithm>
#include <cmath>
#include <limits>

namespace relay {
namespace {

int replyControllerCode(const QByteArray& rawReply)
{
    const qsizetype comma = rawReply.indexOf(',');
    const QByteArray codeBytes = (comma < 0 ? rawReply : rawReply.left(comma)).trimmed();
    bool ok = false;
    const int code = codeBytes.toInt(&ok);
    return ok ? code : std::numeric_limits<int>::min();
}

// A successful stop response must still match the exact command and
// empty result; insignificant formatting differences are not a failure.
bool isSuccessfulResetReply(const QByteArray& reply)
{
    static const QRegularExpression pattern(
        QStringLiteral(R"(^\s*0\s*,\s*\{\s*\}\s*,\s*ResetRobot\s*\(\s*\)\s*;\s*$)"));
    return pattern.match(QString::fromUtf8(reply)).hasMatch();
}

bool isMotionCommand(const QString& name)
{
    static const QStringList motionNames = {
        QStringLiteral("MovL"), QStringLiteral("MovJ"), QStringLiteral("JointMovJ"),
        QStringLiteral("MovLIO"), QStringLiteral("MovJIO"), QStringLiteral("Arc"),
        QStringLiteral("Circle"), QStringLiteral("ServoP"), QStringLiteral("ServoJ")};
    for (const QString& candidate : motionNames) {
        if (name.compare(candidate, Qt::CaseInsensitive) == 0) {
            return true;
        }
    }
    return false;
}

bool isGripperPlaceholderCommand(const QString& name)
{
    return name.startsWith(QStringLiteral("Gripper"), Qt::CaseInsensitive) ||
           name.startsWith(QStringLiteral("Jaw"), Qt::CaseInsensitive);
}

bool validateCompleteCommand(int targetPort, const QByteArray& command)
{
    LegacyCommandFramer parser;
    const QByteArray framed = QByteArray::number(targetPort) + '|' + command;
    const LegacyFeedResult result = parser.feed(framed);
    return !result.fatal && result.commands.size() == 1 && parser.bufferedBytes() == 0 &&
           result.commands.front().command == command.trimmed();
}

} // namespace

RelayRuntime::RelayRuntime(QObject* parent)
    : QObject(parent)
{
    m_dashboardSocket.setProxy(QNetworkProxy::NoProxy);
    m_motionSocket.setProxy(QNetworkProxy::NoProxy);
    m_feedbackSocket.setProxy(QNetworkProxy::NoProxy);
    m_dashboardSocket.setReadBufferSize(kMaxRobotReplyBufferBytes);
    m_motionSocket.setReadBufferSize(kMaxRobotReplyBufferBytes);
    m_feedbackSocket.setReadBufferSize(4 * kFeedbackFrameSize);

    connect(&m_legacyServer, &QTcpServer::newConnection, this, &RelayRuntime::acceptLegacyClient);
    connect(&m_v2Server, &QTcpServer::newConnection, this, &RelayRuntime::acceptV2Client);
    connect(&m_dashboardSocket, &QTcpSocket::readyRead, this, &RelayRuntime::readDashboardReplies);
    connect(&m_motionSocket, &QTcpSocket::readyRead, this, &RelayRuntime::readMotionReplies);
    connect(&m_feedbackSocket, &QTcpSocket::readyRead, this, &RelayRuntime::readFeedback);

    configureRobotSocket(&m_dashboardSocket, kDashboardPort);
    configureRobotSocket(&m_motionSocket, kMotionPort);
    configureRobotSocket(&m_feedbackSocket, kFeedbackPort);

    connect(&m_dashboardSocket, &QTcpSocket::bytesWritten, this, [this] {
        drainSocket(&m_dashboardSocket, &m_dashboardOutput);
    });
    connect(&m_motionSocket, &QTcpSocket::bytesWritten, this, [this] {
        drainSocket(&m_motionSocket, &m_motionOutput);
        scheduleServoDispatch();
    });

    m_housekeepingTimer.setInterval(100);
    connect(&m_housekeepingTimer, &QTimer::timeout, this, &RelayRuntime::expireRequests);
    m_statusHeartbeatTimer.setInterval(200);
    connect(&m_statusHeartbeatTimer, &QTimer::timeout, this, &RelayRuntime::publishHeartbeat);
    m_stateStaleTimer.setSingleShot(true);
    m_stateStaleTimer.setInterval(501);
    connect(&m_stateStaleTimer, &QTimer::timeout, this, [this] {
        publishRelayStatus();
        emit connectionStatusChanged();
    });
    m_robotReconnectTimer.setInterval(1000);
    m_motionSafetyTimer.setInterval(20);
    m_motionSafetyTimer.setTimerType(Qt::PreciseTimer);
    connect(&m_motionSafetyTimer, &QTimer::timeout, this, &RelayRuntime::serviceMotionSafety);
    connect(&m_robotReconnectTimer, &QTimer::timeout, this, [this] {
        if (!m_running) return;
        const auto reconnect = [this](QTcpSocket* socket, quint16 port) {
            if (socket->state() == QAbstractSocket::UnconnectedState) {
                socket->connectToHost(m_robotIp, port);
            }
        };
        reconnect(&m_dashboardSocket, m_dashboardPort);
        reconnect(&m_motionSocket, m_motionPort);
        reconnect(&m_feedbackSocket, m_feedbackPort);
    });
}

RelayRuntime::~RelayRuntime()
{
    stop();
}

void RelayRuntime::configureRobotSocket(QTcpSocket* socket, int port)
{
    connect(socket, &QTcpSocket::connected, this, [socket, port] {
        socket->setSocketOption(QAbstractSocket::LowDelayOption, 1);
        if (port == kMotionPort) socket->setSocketOption(QAbstractSocket::SendBufferSizeSocketOption, 4096);
    });
    connect(socket, &QTcpSocket::connected, this, [this, port] {
        if (port == kDashboardPort && m_safetyStopPending) sendSafetyStop();
        if (port == kFeedbackPort) {
            m_feedbackParser.connected();
            m_stateStore.invalidate(m_feedbackParser.connectionGeneration());
        }
        markPortChanged(port);
        emit logMessage(QStringLiteral(">> Robot port %1 connected.").arg(port));
        publishRelayStatus();
        emit connectionStatusChanged();
    });
    connect(socket, &QTcpSocket::disconnected, this, [this, port] {
        if (m_motionActive && !m_stopping)
            tripMotionSafety(QStringLiteral("robot port disconnected"));
        markPortChanged(port);
        QVector<PendingRequest> interrupted;
        if (port == kDashboardPort) {
            m_dashboardReplyFramer.reset();
            m_dashboardOutput.clear();
            interrupted = m_replyLedger.clearPort(port);
        } else if (port == kMotionPort) {
            m_motionReplyFramer.reset();
            m_motionOutput.clear();
            interrupted = m_replyLedger.clearPort(port);
        } else {
            m_feedbackParser.disconnected();
            m_stateStore.invalidate(m_feedbackParser.connectionGeneration());
            m_stateStaleTimer.stop();
        }
        for (const PendingRequest& request : interrupted) {
            if (request.origin == RequestOrigin::V2 && request.sessionId == m_v2SessionId) {
                queueV2Object(makeError(request.requestId, request.sessionId,
                                        QStringLiteral("robot_port_disconnected"),
                                        QStringLiteral("robot socket disconnected before its reply")));
            } else if (request.origin == RequestOrigin::Legacy8888 &&
                       request.connectionGeneration == m_legacyGeneration) {
                queueLegacyBytes(QStringLiteral("ERROR|robot_port_disconnected|%1;")
                                     .arg(port).toUtf8());
            }
        }
        if (!m_stopping) {
            emit logMessage(QStringLiteral(">> Robot port %1 disconnected; relay_ready=false.").arg(port));
        }
        publishRelayStatus();
        emit connectionStatusChanged();
    });
    connect(socket, &QTcpSocket::errorOccurred, this,
            [this, socket, port](QAbstractSocket::SocketError error) {
        Q_UNUSED(error);
        if (!m_stopping) {
            emit logMessage(QStringLiteral(">> [Error] Robot port %1: %2")
                                .arg(port)
                                .arg(socket->errorString()));
        }
    });
}

bool RelayRuntime::start(const QString& robotIp,
                         quint16 dashboardPort,
                         quint16 motionPort,
                         quint16 feedbackPort,
                         quint16 legacyPort,
                         quint16 v2Port)
{
    if (m_running) {
        return true;
    }
    m_stopping = false;
    if (m_safetyStopPending) { m_safetyStopSent = false; m_safetyStopAck = false; }

    // The Windows client attempts 8891 only once immediately after 8888 connects.
    // Therefore v2 must be listening before the legacy listener is exposed.
    if (!m_v2Server.listen(QHostAddress::Any, v2Port)) {
        emit logMessage(QStringLiteral(">> [Error] Reliable v2 port %1 listen failed: %2")
                            .arg(v2Port)
                            .arg(m_v2Server.errorString()));
        return false;
    }
    if (!m_legacyServer.listen(QHostAddress::Any, legacyPort)) {
        emit logMessage(QStringLiteral(">> [Error] Legacy port %1 listen failed: %2")
                            .arg(legacyPort)
                            .arg(m_legacyServer.errorString()));
        m_v2Server.close();
        return false;
    }

    m_running = true;
    m_robotIp = robotIp;
    m_dashboardPort = dashboardPort;
    m_motionPort = motionPort;
    m_feedbackPort = feedbackPort;
    m_stateStore.invalidate(m_feedbackParser.connectionGeneration());
    m_dashboardSocket.connectToHost(robotIp, dashboardPort);
    m_motionSocket.connectToHost(robotIp, motionPort);
    m_feedbackSocket.connectToHost(robotIp, feedbackPort);
    m_housekeepingTimer.start();
    m_statusHeartbeatTimer.start();
    m_robotReconnectTimer.start();
    m_motionSafetyTimer.start();
    emit logMessage(QStringLiteral(">> Reliable v2 server started on %1 before legacy server on %2.")
                        .arg(m_v2Server.serverPort())
                        .arg(m_legacyServer.serverPort()));
    emit logMessage(QStringLiteral(">> Reply timeout policy: ordinary=%1 ms, EnableRobot=%2 ms")
                        .arg(kRobotReplyTimeoutNs / 1000000LL)
                        .arg(kEnableRobotReplyTimeoutNs / 1000000LL));
    return true;
}

void RelayRuntime::stop()
{
    if (!m_running && !m_legacyServer.isListening() && !m_v2Server.isListening()) {
        return;
    }
    m_stopping = true;
    // Best effort on application shutdown; autonomous recovery requires the
    // relay process to remain alive. Never leave unsent servo targets behind.
    if (m_motionActive) tripMotionSafety(QStringLiteral("relay shutdown"));
    if (m_safetyStopPending) {
        if (m_dashboardSocket.state() == QAbstractSocket::ConnectingState)
            m_dashboardSocket.waitForConnected(100);
        sendSafetyStop();
        if (m_dashboardSocket.bytesToWrite()) m_dashboardSocket.waitForBytesWritten(100);
    }
    m_motionSafetyTimer.stop();
    m_relayUiStateGate.reset();
    ++m_diagnostics.stopCount;
    m_legacyServer.close();
    m_v2Server.close();
    m_housekeepingTimer.stop();
    m_statusHeartbeatTimer.stop();
    m_stateStaleTimer.stop();
    m_robotReconnectTimer.stop();
    clearSessionData();
    closeLegacyClient();
    closeV2Client();
    m_feedbackParser.disconnected();
    m_stateStore.invalidate(m_feedbackParser.connectionGeneration());

    for (QTcpSocket* socket : {&m_feedbackSocket, &m_motionSocket, &m_dashboardSocket}) {
        socket->abort();
    }
    m_running = false;
    m_lastReady = false;
    m_stopping = false;
    emit sessionReset();
    emit connectionStatusChanged();
}

bool RelayRuntime::portConnected(int port) const
{
    const QTcpSocket* socket = nullptr;
    if (port == kDashboardPort) socket = &m_dashboardSocket;
    else if (port == kMotionPort) socket = &m_motionSocket;
    else if (port == kFeedbackPort) socket = &m_feedbackSocket;
    return socket && socket->state() == QAbstractSocket::ConnectedState;
}

void RelayRuntime::setStreamDiagnostics(const StreamDiagnostics& diagnostics)
{
    m_streamDiagnostics = diagnostics;
}

void RelayRuntime::acceptLegacyClient()
{
    while (m_legacyServer.hasPendingConnections()) {
        replaceLegacyClient(m_legacyServer.nextPendingConnection());
    }
}

void RelayRuntime::acceptV2Client()
{
    while (m_v2Server.hasPendingConnections()) {
        replaceV2Client(m_v2Server.nextPendingConnection());
    }
}

void RelayRuntime::replaceLegacyClient(QTcpSocket* socket)
{
    if (m_legacyClient) {
        if (m_motionActive) tripMotionSafety(QStringLiteral("control client replaced"));
        ++m_diagnostics.sessionSwitches;
        closeLegacyClient();
        closeV2Client();
        emit sessionReset();
    }
    ++m_legacyGeneration;
    ++m_diagnostics.legacyConnections;
    m_legacyFramer.reset();
    m_lastControlHeartbeatNs = 0;
    m_pendingServo.reset();
    m_legacyOutput.clear();
    m_legacyClient = socket;
    socket->setParent(this);
    socket->setSocketOption(QAbstractSocket::LowDelayOption, 1);
    socket->setReadBufferSize(kMaxLegacyBufferBytes);
    connect(socket, &QTcpSocket::readyRead, this, &RelayRuntime::readLegacyClient);
    connect(socket, &QTcpSocket::bytesWritten, this, [this] {
        if (m_legacyClient) drainSocket(m_legacyClient, &m_legacyOutput);
    });
    connect(socket, &QTcpSocket::disconnected, this, [this, socket] {
        if (m_legacyClient != socket) return;
        if (m_motionActive) tripMotionSafety(QStringLiteral("control client disconnected"));
        ++m_diagnostics.legacyDisconnects;
        m_replyLedger.clearConnection(RequestOrigin::Legacy8888, m_legacyGeneration);
        m_legacyFramer.reset();
        m_legacyOutput.clear();
        m_legacyClient.clear();
        socket->deleteLater();
        closeV2Client();
        emit sessionReset();
        emit legacyClientChanged(false);
        emit logMessage(QStringLiteral(">> Legacy 8888 client disconnected; session data cleared."));
    });
    emit legacyClientChanged(true);
    emit logMessage(QStringLiteral(">> Legacy 8888 client connected (generation %1).")
                        .arg(m_legacyGeneration));
}

void RelayRuntime::replaceV2Client(QTcpSocket* socket)
{
    if (m_v2Client) {
        ++m_diagnostics.sessionSwitches;
        closeV2Client();
        emit sessionReset();
    }
    ++m_diagnostics.v2Connections;
    m_v2SessionId = QUuid::createUuid().toString(QUuid::WithoutBraces);
    m_v2Handshaken = false;
    m_pushRobotState = true;
    m_pushRelayStatus = true;
    m_v2Parser.reset();
    m_v2Output.clear();
    m_latestV2StateFrame.reset();
    m_latestV2StatusFrame.reset();
    m_v2RobotGate.reset();
    m_haveV2ReportedRobotState=false;
    m_actionGate.beginSession(m_v2SessionId);
    m_v2Client = socket;
    socket->setParent(this);
    socket->setSocketOption(QAbstractSocket::LowDelayOption, 1);
    socket->setReadBufferSize(kMaxV2BodyBytes + 4);
    connect(socket, &QTcpSocket::readyRead, this, &RelayRuntime::readV2Client);
    connect(socket, &QTcpSocket::bytesWritten, this, [this] { drainV2Output(); });
    connect(socket, &QTcpSocket::disconnected, this, [this, socket] {
        if (m_v2Client != socket) return;
        if (m_motionActive) tripMotionSafety(QStringLiteral("telemetry client disconnected"));
        ++m_diagnostics.v2Disconnects;
        const QString oldSession = m_v2SessionId;
        m_v2Client.clear();
        socket->deleteLater();
        m_replyLedger.clearSession(oldSession);
        invalidateV2Session();
        emit sessionReset();
        emit logMessage(QStringLiteral(">> Reliable 8891 client disconnected; old session invalidated."));
    });
}

void RelayRuntime::closeLegacyClient()
{
    m_pendingServo.reset();
    m_lastControlHeartbeatNs = 0;
    if (!m_legacyClient) return;
    QTcpSocket* socket = m_legacyClient;
    m_legacyClient.clear();
    m_replyLedger.clearConnection(RequestOrigin::Legacy8888, m_legacyGeneration);
    m_legacyFramer.reset();
    m_legacyOutput.clear();
    socket->disconnect(this);
    socket->abort();
    socket->deleteLater();
}

void RelayRuntime::closeV2Client()
{
    if (m_v2Client && m_motionActive) tripMotionSafety(QStringLiteral("telemetry client replaced"));
    if (!m_v2Client) {
        invalidateV2Session();
        return;
    }
    QTcpSocket* socket = m_v2Client;
    m_v2Client.clear();
    socket->disconnect(this);
    socket->abort();
    socket->deleteLater();
    invalidateV2Session();
}

void RelayRuntime::invalidateV2Session()
{
    m_v2RobotGate.reset();
    m_haveV2ReportedRobotState=false;
    if (!m_v2SessionId.isEmpty()) {
        m_replyLedger.clearSession(m_v2SessionId);
    }
    m_v2SessionId.clear();
    m_v2Handshaken = false;
    m_v2Parser.reset();
    m_v2Output.clear();
    m_latestV2StateFrame.reset();
    m_latestV2StatusFrame.reset();
    m_actionGate.clear();
}

void RelayRuntime::clearSessionData()
{
    m_pendingServo.reset();
    m_motionActive = false;
    m_lastControlHeartbeatNs = 0;
    m_replyLedger.clearAll();
    m_legacyFramer.reset();
    m_v2Parser.reset();
    m_dashboardReplyFramer.reset();
    m_motionReplyFramer.reset();
    m_legacyOutput.clear();
    m_v2Output.clear();
    m_dashboardOutput.clear();
    m_motionOutput.clear();
    m_latestV2StateFrame.reset();
    m_latestV2StatusFrame.reset();
    m_actionGate.clear();
}

void RelayRuntime::readLegacyClient()
{
    if (!m_legacyClient) return;
    const qint64 receivedNs = steadyNowNs();
    const QByteArray bytes = m_legacyClient->readAll();
    const qsizetype before = m_legacyFramer.bufferedBytes();
    const LegacyFeedResult result = m_legacyFramer.feed(bytes, receivedNs);
    if (before > 0 || (result.commands.isEmpty() && !bytes.isEmpty())) {
        ++m_diagnostics.legacyPartialReads;
    }
    if (result.commands.size() > 1) {
        ++m_diagnostics.legacyCoalescedReads;
    }
    m_diagnostics.legacyFrames += static_cast<quint64>(result.commands.size());
    if (result.fatal) {
        m_pendingServo.reset();
        ++m_diagnostics.legacyParseFailures;
        const ProtocolError error = result.errors.front();
        queueLegacyBytes(QStringLiteral("ERROR|%1|%2;")
                             .arg(error.code, error.detail)
                             .toUtf8());
        if (m_legacyClient) m_legacyClient->disconnectFromHost();
        return;
    }
    for (const LegacyCommand& command : result.commands) {
        if (!m_legacyClient || m_legacyClient->state()!=QAbstractSocket::ConnectedState) break;
        routeLegacyCommand(command, receivedNs);
    }
    // Coalesce a complete receive batch before dispatch. A ResetRobot in
    // the same batch must cancel the pending goal before any robot write.
    scheduleServoDispatch();
}

void RelayRuntime::routeLegacyCommand(const LegacyCommand& command, qint64 receivedNs)
{
    const QString name = commandName(command.command);
    if (command.targetPort == kDashboardPort && command.command.trimmed() == "RelayHeartbeat()") {
        m_lastControlHeartbeatNs = receivedNs;
        return; // Relay-local lease; never forward to the controller.
    }
    const bool motion = command.targetPort == kMotionPort || isMotionCommand(name) ||
                        name.compare(QStringLiteral("MoveJog"), Qt::CaseInsensitive) == 0;
    if (motion && (!motionLeaseHealthy() || m_safetyStopPending)) {
        const auto reason=motionBlockReason();
        if (m_motionActive || m_pendingServo) {
            tripMotionSafety(QStringLiteral("motion lease invalid: ")+reason);
        } else {
            queueLegacyBytes(QStringLiteral("ERROR|motion_interlocked|%1;").arg(reason).toUtf8());
            emit logMessage(QStringLiteral(">> Motion rejected before routing: %1 (%2)").arg(name,reason));
        }
        return;
    }
    if (m_safetyStopPending && name != QStringLiteral("RobotMode") &&
        name != QStringLiteral("GetPose") && name != QStringLiteral("GetAngle") &&
        name != QStringLiteral("GetErrorID") && name != QStringLiteral("EmergencyStop") &&
        name != QStringLiteral("DisableRobot")) {
        // A duplicate stop cannot start a new stop generation or replace
        // the original ACK. Report the existing independent stop as a
        // correlated refusal, never as a successful stop or a transport fault.
        if(name==QStringLiteral("ResetRobot") &&
           command.targetPort==kDashboardPort &&
           command.command.trimmed()=="ResetRobot()")
            rejectUnroutedLegacy(name,QStringLiteral("stop_already_pending"),motionBlockReason());
        else
            rejectUnroutedLegacy(name,QStringLiteral("stop_pending"),motionBlockReason());
        return;
    }
    if (isGripperPlaceholderCommand(name)) {
        const ProtocolError error = m_gripper.rejectUnavailableCommand();
        rejectUnroutedLegacy(name,error.code,error.detail);
        return;
    }
    // Restored the original 8888 -> 30003 ServoP path for the
    // manually armed Touch teleop controller. It is a non-blocking stream,
    // not an ordinary queued motion/reply. Do NOT enable v2 motion here.
    if (name.compare(QStringLiteral("ServoP"), Qt::CaseInsensitive) == 0 &&
        command.targetPort != kMotionPort) {
        queueLegacyBytes("ERROR|servop_requires_30003|ServoP must use motion port;");
        return;
    }
    if (name.compare(QStringLiteral("ServoP"), Qt::CaseInsensitive) == 0 ||
        name.compare(QStringLiteral("ServoJ"), Qt::CaseInsensitive) == 0) {
        if (command.targetPort != kMotionPort) {
            queueLegacyBytes("ERROR|servo_requires_30003|invalid servo port;");
            return;
        }
        m_pendingServo = PendingServo{command.command, receivedNs};
        return; // One replaceable slot; dispatch after parsing the receive batch.
    }
    if (name.compare(QStringLiteral("ResetRobot"), Qt::CaseInsensitive) == 0) {
        if (command.targetPort != kDashboardPort) return;
        m_pendingServo.reset();
        const bool congested = m_motionSocket.bytesToWrite() || m_motionOutput.pendingBytes();
        m_motionOutput.clear();
        m_motionActive = false;
        // Ordinary clutch release must preserve the feedback-visible channel.
        // Abort only a congested transport; unsent application goals are gone.
        if (congested) m_motionSocket.abort();
        ++m_motionStopEpoch;
        m_lastMotionStopReason = QStringLiteral("operator ResetRobot");
        m_safetyStopPending = true;
        m_safetyStopAck = false;
        m_safetyStopSent = false;
        publishRelayStatus();
        // Normal operator stop retains the legacy reply ledger below.
    }
    if (motion && (m_pendingServo || m_motionSocket.bytesToWrite() ||
                   m_motionOutput.pendingBytes())) {
        tripMotionSafety(QStringLiteral("motion transport congested"));
        return;
    }
    QTcpSocket* socket = command.targetPort == kDashboardPort ? &m_dashboardSocket : &m_motionSocket;
    ShortWriteBuffer* output = command.targetPort == kDashboardPort ? &m_dashboardOutput : &m_motionOutput;
    if (socket->state() != QAbstractSocket::ConnectedState) {
        if (!motion && command.targetPort==kDashboardPort &&
            name!=QStringLiteral("ResetRobot") &&
            name!=QStringLiteral("EmergencyStop") &&
            name!=QStringLiteral("DisableRobot")) {
            rejectUnroutedLegacy(name,QStringLiteral("robot_port_disconnected"),
                QStringLiteral("port=%1").arg(command.targetPort));
        } else {
            queueLegacyBytes(QStringLiteral("ERROR|robot_port_disconnected|%1;")
                                 .arg(command.targetPort).toUtf8());
        }
        return;
    }
    if (!routeToRobot(command.targetPort, command.command, output)) {
        queueLegacyBytes(QStringLiteral("ERROR|robot_write_queue_full|%1;")
                             .arg(command.targetPort)
                             .toUtf8());
        return;
    }
    if (motion) {
        m_motionActive = true;
        m_motionWriteStartedNs = receivedNs;
    }
    if (name.compare(QStringLiteral("ResetRobot"), Qt::CaseInsensitive) == 0) {
        m_safetyStopSent = true;
        m_safetyStopSentNs = receivedNs;
    }
    if (commandExpectsControllerReply(command.command)) {
        PendingRequest request;
        request.origin = RequestOrigin::Legacy8888;
        request.connectionGeneration = m_legacyGeneration;
        request.command = command.command;
        request.relayReceiveSteadyNs = receivedNs;
        request.deadlineSteadyNs = receivedNs + robotReplyTimeoutNs(command.command);
        m_replyLedger.enqueue(command.targetPort, request);
    }
    const double elapsedMs = static_cast<double>(steadyNowNs() - receivedNs) / 1.0e6;
    emit commandRouted(command.targetPort, command.command, elapsedMs);
}

void RelayRuntime::readV2Client()
{
    if (!m_v2Client) return;
    const qint64 receivedNs = steadyNowNs();
    const V2FeedResult result = m_v2Parser.feed(m_v2Client->readAll());
    m_diagnostics.v2ReceivedFrames += static_cast<quint64>(result.messages.size());
    if (result.fatal) {
        const ProtocolError error = result.errors.front();
        protocolCloseV2(QStringLiteral("0"), error.code, error.detail);
        return;
    }
    for (const QJsonObject& object : result.messages) {
        handleV2Message(object, receivedNs);
        if (!m_v2Client) break;
    }
}

void RelayRuntime::handleV2Message(const QJsonObject& object, qint64 receivedNs)
{
    const QString requestId = object.value(QStringLiteral("request_id")).toString();
    const QString type = object.value(QStringLiteral("type")).toString();
    const QString session = object.value(QStringLiteral("session_id")).toString();
    if (!m_v2Handshaken) {
        if (type != QStringLiteral("hello")) {
            protocolCloseV2(requestId, QStringLiteral("hello_required"),
                            QStringLiteral("hello must be the first v2 message"));
            return;
        }
        handleHello(object);
        return;
    }
    if (requestId == QStringLiteral("0")) {
        protocolCloseV2(requestId, QStringLiteral("invalid_request_id"),
                        QStringLiteral("client requests must not use request_id 0"));
        return;
    }
    if (session.isEmpty() || session != m_v2SessionId) {
        protocolCloseV2(requestId, QStringLiteral("session_mismatch"),
                        QStringLiteral("message session is empty, stale, or belongs to another connection"));
        return;
    }
    if (type == QStringLiteral("command")) {
        handleV2Command(object, receivedNs);
    } else if (type == QStringLiteral("stream_control")) {
        handleStreamControl(object);
    } else {
        protocolCloseV2(requestId, QStringLiteral("invalid_client_type"),
                        QStringLiteral("client may send only command or stream_control after hello"));
    }
}

void RelayRuntime::handleHello(const QJsonObject& object)
{
    const QString requestId = object.value(QStringLiteral("request_id")).toString();
    if (requestId == QStringLiteral("0") || !object.value(QStringLiteral("session_id")).toString().isEmpty() ||
        object.value(QStringLiteral("client")).toString() != QStringLiteral("touchvla_windows") ||
        !object.value(QStringLiteral("capabilities")).isArray()) {
        protocolCloseV2(requestId, QStringLiteral("invalid_hello"),
                        QStringLiteral("hello requires Windows client, nonzero request, empty session and capabilities"));
        return;
    }
    const QJsonArray capabilities = object.value(QStringLiteral("capabilities")).toArray();
    m_pushRobotState = capabilities.contains(QStringLiteral("robot_state"));
    m_pushRelayStatus = capabilities.contains(QStringLiteral("relay_status"));
    m_v2Handshaken = true;
    ++m_diagnostics.v2Handshakes;
    queueV2Object({{QStringLiteral("v"), 2},
                   {QStringLiteral("type"), QStringLiteral("hello_ack")},
                   {QStringLiteral("request_id"), requestId},
                   {QStringLiteral("session_id"), m_v2SessionId}});
    publishRelayStatus();
    const RobotStateSnapshot state = m_stateStore.latest();
    if(state.valid) {
        publishRobotState(state);
        m_lastV2ReportedRobotState=state;
        m_haveV2ReportedRobotState=true;
        m_v2RobotGate.allow(steadyNowNs(),true);
    }
}

void RelayRuntime::handleV2Command(const QJsonObject& object, qint64 receivedNs)
{
    const QString requestId = object.value(QStringLiteral("request_id")).toString();
    if (m_replyLedger.hasV2Request(m_v2SessionId, requestId)) {
        queueV2Object(makeError(requestId, m_v2SessionId, QStringLiteral("duplicate_request_id"),
                                QStringLiteral("request_id is already awaiting a controller reply")));
        return;
    }
    const QJsonValue portValue = object.value(QStringLiteral("target_port"));
    const QJsonValue commandValue = object.value(QStringLiteral("command"));
    if (!portValue.isDouble() || !commandValue.isString()) {
        protocolCloseV2(requestId, QStringLiteral("invalid_command"),
                        QStringLiteral("command requires integer target_port and string command"));
        return;
    }
    const double targetPortNumber = portValue.toDouble();
    if (!std::isfinite(targetPortNumber) || targetPortNumber != std::floor(targetPortNumber)) {
        protocolCloseV2(requestId, QStringLiteral("invalid_command"),
                        QStringLiteral("target_port must be an integer"));
        return;
    }
    const int targetPort = portValue.toInt();
    const QByteArray command = commandValue.toString().toUtf8();
    if ((targetPort != kDashboardPort && targetPort != kMotionPort) || command.isEmpty() ||
        command.size() > kMaxLegacyCommandBytes || !validateCompleteCommand(targetPort, command)) {
        protocolCloseV2(requestId, QStringLiteral("invalid_command"),
                        QStringLiteral("target must be 29999/30003 and command must be one bounded complete call"));
        return;
    }
    if (object.contains(QStringLiteral("client_send_unix_ns")) &&
        (!object.value(QStringLiteral("client_send_unix_ns")).isString() ||
         !isDecimalId(object.value(QStringLiteral("client_send_unix_ns")).toString()))) {
        protocolCloseV2(requestId, QStringLiteral("invalid_client_timestamp"),
                        QStringLiteral("client_send_unix_ns must be an unsigned decimal string"));
        return;
    }

    const QString name = commandName(command);
    if (isGripperPlaceholderCommand(name)) {
        const ProtocolError error = m_gripper.rejectUnavailableCommand();
        queueV2Object(makeError(requestId, m_v2SessionId, error.code, error.detail));
        return;
    }
    if (targetPort == kMotionPort || isMotionCommand(name) ||
        name.compare(QStringLiteral("MoveJog"), Qt::CaseInsensitive) == 0) {
        if (object.contains(QStringLiteral("control_generation")) ||
            object.contains(QStringLiteral("action_seq")) || object.contains(QStringLiteral("ttl_ms"))) {
            if (!object.value(QStringLiteral("control_generation")).isString() ||
                !object.value(QStringLiteral("action_seq")).isString() ||
                !object.value(QStringLiteral("ttl_ms")).isDouble()) {
                queueV2Object(makeError(requestId, m_v2SessionId, QStringLiteral("invalid_action_fields"),
                                        QStringLiteral("generation/action_seq are decimal strings and ttl_ms is numeric")));
                return;
            }
            const double ttlMs = object.value(QStringLiteral("ttl_ms")).toDouble();
            if (!std::isfinite(ttlMs) || ttlMs <= 0.0 || ttlMs > 60000.0) {
                queueV2Object(makeError(requestId, m_v2SessionId, QStringLiteral("invalid_ttl"),
                                        QStringLiteral("ttl_ms must be finite and in (0, 60000]")));
                return;
            }
            const ActionDecision decision = m_actionGate.offer(
                {m_v2SessionId,
                 object.value(QStringLiteral("control_generation")).toString(),
                 object.value(QStringLiteral("action_seq")).toString(),
                 receivedNs,
                 static_cast<qint64>(ttlMs * 1.0e6),
                 command});
            if (!decision.accepted) {
                queueV2Object(makeError(requestId, m_v2SessionId, decision.errorCode,
                                        QStringLiteral("continuous target rejected before robot write")));
                return;
            }
        }
        if (!kV2MotionProductionEnabled) {
            m_actionGate.beginSession(m_v2SessionId);
            queueV2Object(makeError(requestId, m_v2SessionId,
                                    QStringLiteral("v2_motion_path_disabled"),
                                    QStringLiteral("v2 motion forwarding is offline-prepared and production-disabled")));
            return;
        }
    }

    // 8891 is diagnostic only. Do not allow another owner to reset/enable
    // the robot or bypass the leased 8888 motion/stop path via dashboard.
    const QStringList readOnly = {"RobotMode", "GetPose", "GetAngle", "GetErrorID", "InverseSolution"};
    if (!readOnly.contains(name) || (m_safetyStopPending && name == "InverseSolution")) {
        queueV2Object(makeError(requestId, m_v2SessionId, QStringLiteral("v2_command_not_read_only"),
                               QStringLiteral("use the leased legacy control channel")));
        return;
    }

    QTcpSocket* socket = targetPort == kDashboardPort ? &m_dashboardSocket : &m_motionSocket;
    ShortWriteBuffer* output = targetPort == kDashboardPort ? &m_dashboardOutput : &m_motionOutput;
    if (socket->state() != QAbstractSocket::ConnectedState) {
        queueV2Object(makeError(requestId, m_v2SessionId, QStringLiteral("robot_port_disconnected"),
                                QStringLiteral("target robot socket is not connected")));
        return;
    }
    if (!routeToRobot(targetPort, command, output)) {
        queueV2Object(makeError(requestId, m_v2SessionId, QStringLiteral("robot_write_queue_full"),
                                QStringLiteral("robot socket output is bounded and currently full")));
        return;
    }
    if (!commandExpectsControllerReply(command)) {
        queueV2Object({{QStringLiteral("v"), 2},
                       {QStringLiteral("type"), QStringLiteral("reply")},
                       {QStringLiteral("request_id"), requestId},
                       {QStringLiteral("session_id"), m_v2SessionId},
                       {QStringLiteral("target_port"), targetPort},
                       {QStringLiteral("command_name"), name},
                       {QStringLiteral("write_ack"), true},
                       {QStringLiteral("semantics"), QStringLiteral("bytes_accepted_by_relay_socket")}});
        return;
    }
    PendingRequest request;
    request.origin = RequestOrigin::V2;
    request.sessionId = m_v2SessionId;
    request.requestId = requestId;
    request.command = command;
    request.relayReceiveSteadyNs = receivedNs;
    request.deadlineSteadyNs = receivedNs + robotReplyTimeoutNs(command);
    m_replyLedger.enqueue(targetPort, request);
    emit commandRouted(targetPort, command, static_cast<double>(steadyNowNs() - receivedNs) / 1.0e6);
}

void RelayRuntime::handleStreamControl(const QJsonObject& object)
{
    const QString requestId = object.value(QStringLiteral("request_id")).toString();
    if (object.contains(QStringLiteral("robot_state"))) {
        if (!object.value(QStringLiteral("robot_state")).isBool()) {
            protocolCloseV2(requestId, QStringLiteral("invalid_stream_control"),
                            QStringLiteral("robot_state must be boolean"));
            return;
        }
        m_pushRobotState = object.value(QStringLiteral("robot_state")).toBool();
    }
    if (object.contains(QStringLiteral("relay_status"))) {
        if (!object.value(QStringLiteral("relay_status")).isBool()) {
            protocolCloseV2(requestId, QStringLiteral("invalid_stream_control"),
                            QStringLiteral("relay_status must be boolean"));
            return;
        }
        m_pushRelayStatus = object.value(QStringLiteral("relay_status")).toBool();
    }
    queueV2Object({{QStringLiteral("v"), 2},
                   {QStringLiteral("type"), QStringLiteral("reply")},
                   {QStringLiteral("request_id"), requestId},
                   {QStringLiteral("session_id"), m_v2SessionId},
                   {QStringLiteral("stream_control_applied"), true}});
}

void RelayRuntime::readDashboardReplies()
{
    handleRobotReplies(kDashboardPort, &m_dashboardReplyFramer, m_dashboardSocket.readAll());
}

void RelayRuntime::readMotionReplies()
{
    handleRobotReplies(kMotionPort, &m_motionReplyFramer, m_motionSocket.readAll());
}

void RelayRuntime::handleRobotReplies(int targetPort,
                                      RobotReplyFramer* framer,
                                      const QByteArray& bytes)
{
    const qint64 receivedNs = steadyNowNs();
    const ReplyFeedResult result = framer->feed(bytes);
    if (result.fatal) {
        emit logMessage(QStringLiteral(">> [Error] Robot %1 reply framing failed: %2")
                            .arg(targetPort)
                            .arg(result.errors.front().code));
        return;
    }
    for (const QByteArray& reply : result.replies) {
        if (targetPort == kDashboardPort && m_safetyStopPending && m_safetyStopSent &&
            isSuccessfulResetReply(reply)) {
            m_safetyStopAck = true;
            m_safetyStopAckSeq = m_stateStore.latest().stateSeq;
        }
        // ServoP is a no-wait online command. Some firmware replies anyway.
        // Ignore benign echoes, but surface controller errors to the 8888
        // control client so it can stop immediately; do not corrupt FIFO
        // reply matching for other commands.
        if(targetPort==kMotionPort && reply.contains("ServoP(")) {
            if(replyControllerCode(reply)!=0) {
                queueLegacyBytes(reply);
                emit logMessage(QStringLiteral(">> ServoP controller error: %1")
                                .arg(QString::fromUtf8(reply.left(160))));
            }
            continue;
        }
        if (replyControllerCode(reply) == std::numeric_limits<int>::min()) {
            emit logMessage(QStringLiteral(">> Robot %1 invalid/orphan reply discarded: %2")
                                .arg(targetPort)
                                .arg(QString::fromUtf8(reply.left(160))));
            continue;
        }
        const ReplyMatch match = m_replyLedger.match(targetPort, reply, receivedNs);
        if (match.orphan) {
            emit logMessage(QStringLiteral(">> Robot %1 orphan_reply discarded: %2")
                                .arg(targetPort)
                                .arg(QString::fromUtf8(reply.left(160))));
        } else {
            deliverReply(targetPort, match);
        }
    }
}

void RelayRuntime::deliverReply(int targetPort, const ReplyMatch& match)
{
    if (!match.request.has_value()) return;
    const PendingRequest& request = *match.request;
    if (request.origin == RequestOrigin::Legacy8888) {
        if (request.connectionGeneration == m_legacyGeneration && m_legacyClient) {
            queueLegacyBytes(match.rawReply);
        }
    } else if (m_v2Client && m_v2Handshaken && request.sessionId == m_v2SessionId) {
        queueV2Object({{QStringLiteral("v"), 2},
                       {QStringLiteral("type"), QStringLiteral("reply")},
                       {QStringLiteral("request_id"), request.requestId},
                       {QStringLiteral("session_id"), request.sessionId},
                       {QStringLiteral("target_port"), targetPort},
                       {QStringLiteral("command_name"), commandName(request.command)},
                       {QStringLiteral("controller_code"), replyControllerCode(match.rawReply)},
                       {QStringLiteral("raw_reply"), QString::fromUtf8(match.rawReply)},
                       {QStringLiteral("relay_receive_steady_ns"),
                        QString::number(request.relayReceiveSteadyNs)},
                       {QStringLiteral("robot_reply_receive_steady_ns"),
                        QString::number(match.robotReplyReceiveSteadyNs)}});
    }
    emit robotReplyObserved(targetPort, match.rawReply,
                            static_cast<double>(steadyNowNs() - match.robotReplyReceiveSteadyNs) / 1.0e6);
}

bool RelayRuntime::routeToRobot(int targetPort,
                                const QByteArray& command,
                                ShortWriteBuffer* writeBuffer)
{
    QTcpSocket* socket = targetPort == kDashboardPort ? &m_dashboardSocket : &m_motionSocket;
    if (!socket || socket->state() != QAbstractSocket::ConnectedState ||
        socket->bytesToWrite() + writeBuffer->pendingBytes() + command.size() > kMaxSocketOutputBytes ||
        !writeBuffer->enqueue(command)) {
        ++m_diagnostics.robotWriteRejects;
        return false;
    }
    drainSocket(socket, writeBuffer);
    return true;
}

void RelayRuntime::rejectUnroutedLegacy(const QString& name,const QString& code,
                                       const QString& detail)
{
    // Definitely not forwarded. Keep the ERROR prefix for older clients.
    // The paired client may complete only a matching ordinary operation.
    if(m_motionActive || m_pendingServo) {
        tripMotionSafety(QStringLiteral("command rejected during motion: %1 (%2)").arg(name,code));
        return;
    }
    queueLegacyBytes(QStringLiteral("ERROR|command_rejected|command=%1,reason=%2,%3;")
        .arg(name,code,detail).toUtf8());
    emit logMessage(QStringLiteral(">> Command rejected before routing: %1 (%2) %3")
        .arg(name,code,detail));
}

QString RelayRuntime::motionLeaseProblem() const
{
    const qint64 now=steadyNowNs();
    const auto input=relayStatusInput();
    const auto& state=input.state;
    if(!m_legacyClient)return QStringLiteral("8888 client missing");
    if(m_lastControlHeartbeatNs<=0)return QStringLiteral("control heartbeat missing");
    if(now-m_lastControlHeartbeatNs>500*1000*1000LL)
        return QStringLiteral("control heartbeat age=%1 ms").arg((now-m_lastControlHeartbeatNs)/1000000);
    if(!relayReady(input))
        return QStringLiteral("robot feedback or ports invalid, age=%1 ms, ports=%2/%3/%4")
            .arg(stateAgeMs(input),0,'f',0).arg(input.port29999Connected)
            .arg(input.port30003Connected).arg(input.port30004Connected);
    if(!state.enableStatus)return QStringLiteral("robot disabled");
    if(state.errorStatus)return QStringLiteral("robot error");
    if(state.dragStatus)return QStringLiteral("robot dragging");
    if(state.jogStatus)return QStringLiteral("robot jogging");
    if(state.pauseCmdFlag)return QStringLiteral("robot paused");
    if(state.robotMode!=5 && state.robotMode!=7)
        return QStringLiteral("robot mode=%1 does not permit motion").arg(state.robotMode);
    return {};
}

QString RelayRuntime::motionBlockReason() const
{
    if(!m_safetyStopPending)return motionLeaseProblem();
    const auto s=m_stateStore.latest();
    double maxTcp=0, maxJoint=0;
    for(double speed:s.tcpSpeedActual) maxTcp=std::max(maxTcp,std::abs(speed));
    for(double speed:s.qdActual) maxJoint=std::max(maxJoint,std::abs(speed));
    return QStringLiteral("stop pending ACK=%1 seq=%2 postACK=%3 mode=%4 running=%5 queued=%6 drag=%7 jog=%8 error=%9")
        .arg(m_safetyStopAck).arg(s.stateSeq).arg(m_safetyStopAckSeq)
        .arg(s.robotMode).arg(s.runningStatus).arg(s.runQueuedCmd)
        .arg(s.dragStatus).arg(s.jogStatus).arg(s.errorStatus)
        + QStringLiteral(" enabled=%1 paused=%2 age=%3ms maxTCP=%4 maxJoint=%5 cause=%6")
            .arg(s.enableStatus).arg(s.pauseCmdFlag).arg(stateAgeMs(relayStatusInput()),0,'f',0)
            .arg(maxTcp,0,'f',3).arg(maxJoint,0,'f',3).arg(m_lastMotionStopReason);
}

bool RelayRuntime::motionLeaseHealthy() const
{
    return motionLeaseProblem().isEmpty();
}

void RelayRuntime::tripMotionSafety(const QString& reason)
{
    m_motionActive = false; // Set first: socket abort emits disconnected synchronously.
    m_pendingServo.reset();
    m_motionOutput.clear();
    m_motionWriteStartedNs = 0;
    m_lastControlHeartbeatNs = 0;
    ++m_motionStopEpoch;
    m_lastMotionStopReason = reason;
    m_safetyStopPending = true;
    m_safetyStopSent = false;
    m_safetyStopAck = false;
    // Report the first causal error before aborting robot sockets: their
    // disconnected handlers may themselves enqueue interrupted-query errors.
    queueLegacyBytes("ERROR|motion_safety_stop|" + reason.toUtf8() + ";");
    m_motionSocket.abort();
    // A new dashboard TCP stream prevents old queries/replies from preceding
    // or acknowledging this independent stop. Never enqueue stop behind work.
    m_dashboardOutput.clear();
    m_dashboardSocket.abort();
    m_dashboardSocket.connectToHost(m_robotIp, m_dashboardPort);
    if (m_legacyClient) m_legacyClient->disconnectFromHost();
    emit logMessage(QStringLiteral(">> Motion safety stop: %1; reconnect required.").arg(reason));
}

void RelayRuntime::sendSafetyStop()
{
    if (!m_safetyStopPending || m_safetyStopSent || m_safetyStopAck ||
        m_dashboardSocket.state() != QAbstractSocket::ConnectedState) return;
    if (routeToRobot(kDashboardPort, "ResetRobot()", &m_dashboardOutput)) {
        m_safetyStopSent = true;
        m_safetyStopSentNs = steadyNowNs();
    }
}

void RelayRuntime::scheduleServoDispatch()
{
    if (!m_pendingServo || m_servoDispatchScheduled || m_safetyStopPending) return;
    m_servoDispatchScheduled = true;
    // Restore arrival-driven online control without synchronous per-command
    // writes. The 20 ms timer is a watchdog/fallback, not a send-rate clock.
    // Queuing also leaves the age check effective after an event-loop stall.
    QTimer::singleShot(0, this, [this] {
        m_servoDispatchScheduled = false;
        if (m_pendingServo) serviceMotionSafety();
    });
}

void RelayRuntime::serviceMotionSafety()
{
    const qint64 now = steadyNowNs();
    if (m_safetyStopPending) {
        const auto state = m_stateStore.latest();
        // Stop completion is not permission to move. In particular an
        // acknowledged, stationary disabled/alarm robot must be able to
        // receive an explicit recovery command. The independent motion
        // lease still requires enabled/no error and an allowed robot mode.
        const bool stoppedMode =
            (state.robotMode == 5 && !state.errorStatus) ||
            (state.robotMode == 4 && !state.enableStatus && !state.errorStatus) ||
            (state.robotMode == 9 && state.errorStatus);
        bool idle = state.valid && state.stateSeq > m_safetyStopAckSeq &&
            state.relayReceiveSteadyNs > 0 && now >= state.relayReceiveSteadyNs &&
            now - state.relayReceiveSteadyNs <= kStateFreshnessNs &&
            stoppedMode && !state.runningStatus && !state.runQueuedCmd &&
            !state.dragStatus && !state.jogStatus && !state.pauseCmdFlag;
        for (double speed : state.tcpSpeedActual) idle = idle && std::abs(speed) < 0.1;
        for (double speed : state.qdActual) idle = idle && std::abs(speed) < 0.1;
        if (m_safetyStopAck && idle) {
            m_safetyStopPending = false;
            m_safetyStopSent = false;
            publishRelayStatus();
            emit logMessage(QStringLiteral(">> Stop acknowledged and fresh physical idle confirmed. Mode=%1; motion lease: %2")
                .arg(state.robotMode).arg(motionLeaseHealthy()?QStringLiteral("ready"):motionLeaseProblem()));
        } else if (!m_safetyStopAck && m_safetyStopSent &&
                   now - m_safetyStopSentNs > kRobotReplyTimeoutNs) {
            m_safetyStopSent = false;
            m_dashboardSocket.abort();
            m_dashboardSocket.connectToHost(m_robotIp, m_dashboardPort);
        } else sendSafetyStop();
        return;
    }
    if (m_motionActive && !motionLeaseHealthy()) {
        tripMotionSafety(QStringLiteral("heartbeat or robot feedback expired: ")+motionLeaseProblem());
        return;
    }
    if (m_motionSocket.bytesToWrite() || m_motionOutput.pendingBytes()) {
        if (m_motionActive && now - m_motionWriteStartedNs > 100 * 1000 * 1000LL)
            tripMotionSafety(QStringLiteral("motion write exceeded 100 ms"));
        return;
    }
    if (!m_pendingServo) return;
    const auto target = *m_pendingServo;
    m_pendingServo.reset();
    if (now - target.receivedNs > 100 * 1000 * 1000LL || !motionLeaseHealthy()) {
        tripMotionSafety(QStringLiteral("servo target expired or lease invalid: target age=%1 ms, %2")
            .arg((now-target.receivedNs)/1000000).arg(motionLeaseProblem()));
        return;
    }
    m_motionWriteStartedNs = now;
    m_motionActive = true;
    if (!routeToRobot(kMotionPort, target.command, &m_motionOutput)) {
        tripMotionSafety(QStringLiteral("servo write failed"));
        return;
    }
    emit commandRouted(kMotionPort, target.command, double(now - target.receivedNs) / 1.0e6);
}

void RelayRuntime::drainSocket(QTcpSocket* socket, ShortWriteBuffer* writeBuffer)
{
    if (!socket || socket->state() != QAbstractSocket::ConnectedState) return;
    writeBuffer->drain([socket](const char* data, qint64 size) { return socket->write(data, size); });
}

bool RelayRuntime::queueLegacyBytes(const QByteArray& bytes)
{
    if (!m_legacyClient ||
        m_legacyClient->bytesToWrite() + m_legacyOutput.pendingBytes() + bytes.size() >
            kMaxSocketOutputBytes ||
        !m_legacyOutput.enqueue(bytes)) {
        return false;
    }
    drainSocket(m_legacyClient, &m_legacyOutput);
    return true;
}

bool RelayRuntime::queueV2Object(const QJsonObject& object, bool stateUpdate, bool statusUpdate)
{
    if (!m_v2Client) return false;
    const QByteArray frame = encodeV2Frame(object);
    if (frame.isEmpty()) return false;
    const qsizetype outstanding = m_v2Client->bytesToWrite() + m_v2Output.pendingBytes();
    if ((stateUpdate || statusUpdate) && outstanding >= kSlowV2ThresholdBytes) {
        std::optional<QByteArray>& latest = stateUpdate ? m_latestV2StateFrame : m_latestV2StatusFrame;
        if (latest.has_value()) ++m_diagnostics.v2StateOverwrites;
        latest = frame;
        return true;
    }
    if (outstanding + frame.size() > kMaxSocketOutputBytes || !m_v2Output.enqueue(frame)) {
        ++m_diagnostics.v2SendRejects;
        return false;
    }
    ++m_diagnostics.v2SentFrames;
    drainV2Output();
    return true;
}

void RelayRuntime::drainV2Output()
{
    if (!m_v2Client || m_v2Client->state() != QAbstractSocket::ConnectedState) return;
    drainSocket(m_v2Client, &m_v2Output);
    if (m_v2Client->bytesToWrite() + m_v2Output.pendingBytes() < kSlowV2ThresholdBytes / 2) {
        for (std::optional<QByteArray>* latest : {&m_latestV2StatusFrame, &m_latestV2StateFrame}) {
            if (latest->has_value() &&
                m_v2Output.enqueue(**latest)) {
                latest->reset();
                ++m_diagnostics.v2SentFrames;
                drainSocket(m_v2Client, &m_v2Output);
            }
        }
    }
}

void RelayRuntime::readFeedback()
{
    const FeedbackFeedResult result =
        m_feedbackParser.feed(m_feedbackSocket.readAll(), steadyNowNs(), unixNowNs());
    for (const ProtocolError& error : result.errors) {
        emitFeedbackErrorLimited(error);
    }
    for (const RobotStateSnapshot& state : result.states) {
        // Preserve EVERY feedback frame in the internal state store.
        // Limit ordinary 8891 pushes to 50Hz to keep status heartbeats
        // responsive under 30004 bursts or camera processing load.
        m_stateStore.publish(state);
        const bool urgent=!m_haveV2ReportedRobotState ||
            state.errorStatus!=m_lastV2ReportedRobotState.errorStatus ||
            state.enableStatus!=m_lastV2ReportedRobotState.enableStatus ||
            state.dragStatus!=m_lastV2ReportedRobotState.dragStatus ||
            state.jogStatus!=m_lastV2ReportedRobotState.jogStatus ||
            state.pauseCmdFlag!=m_lastV2ReportedRobotState.pauseCmdFlag ||
            state.robotMode!=m_lastV2ReportedRobotState.robotMode ||
            state.runningStatus!=m_lastV2ReportedRobotState.runningStatus ||
            state.user!=m_lastV2ReportedRobotState.user ||
            state.tool!=m_lastV2ReportedRobotState.tool;
        if(m_v2Client && m_v2Handshaken && m_pushRobotState) {
            if(m_v2RobotGate.allow(steadyNowNs(),urgent)) {
                publishRobotState(state);
                m_lastV2ReportedRobotState=state;
                m_haveV2ReportedRobotState=true;
            } else {
                ++m_diagnostics.v2StateRateLimited;
            }
        }
    }
    if (!result.states.isEmpty()) {
        m_stateStaleTimer.start();
        if(m_relayUiStateGate.allow(steadyNowNs()))
            emit robotStateAvailable();
        const bool ready = relayReady(relayStatusInput());
        if (ready != m_lastReady) {
            publishRelayStatus();
            emit connectionStatusChanged();
        }
        m_lastReady = ready;
    }
}

void RelayRuntime::publishRobotState(const RobotStateSnapshot& state)
{
    if (m_v2Client && m_v2Handshaken && m_pushRobotState) {
        queueV2Object(robotStateJson(state, m_v2SessionId), true, false);
    }
}

RelayStatusInput RelayRuntime::relayStatusInput() const
{
    RelayStatusInput input;
    input.port29999Connected = portConnected(kDashboardPort);
    input.port30003Connected = portConnected(kMotionPort);
    input.port30004Connected = portConnected(kFeedbackPort);
    input.nowSteadyNs = steadyNowNs();
    input.state = m_stateStore.latest();
    return input;
}

QJsonObject RelayRuntime::enrichedRelayStatus() const
{
    QJsonObject status = relayStatusJson(relayStatusInput(), m_v2SessionId);
    const FeedbackStats feedback = m_feedbackParser.stats();
    status.insert(QStringLiteral("feedback_bytes"), QString::number(feedback.bytesReceived));
    status.insert(QStringLiteral("feedback_valid_frames"), QString::number(feedback.validFrames));
    status.insert(QStringLiteral("feedback_invalid_frames"), QString::number(feedback.invalidFrames));
    status.insert(QStringLiteral("feedback_message_size_errors"),
                  QString::number(feedback.messageSizeErrors));
    status.insert(QStringLiteral("feedback_test_value_errors"),
                  QString::number(feedback.testValueErrors));
    status.insert(QStringLiteral("feedback_non_finite_errors"),
                  QString::number(feedback.nonFiniteErrors));
    status.insert(QStringLiteral("feedback_invalid_flag_errors"),
                  QString::number(feedback.invalidFlagErrors));
    status.insert(QStringLiteral("feedback_misaligned_bytes"), QString::number(feedback.misalignedBytes));
    status.insert(QStringLiteral("feedback_resync_count"), QString::number(feedback.resyncCount));
    status.insert(QStringLiteral("feedback_buffer_drops"), QString::number(feedback.bufferDrops));
    status.insert(QStringLiteral("orphan_29999"), QString::number(m_replyLedger.orphanCount(kDashboardPort)));
    status.insert(QStringLiteral("orphan_30003"), QString::number(m_replyLedger.orphanCount(kMotionPort)));
    status.insert(QStringLiteral("reply_timeout_29999"),
                  QString::number(m_replyLedger.timeoutCount(kDashboardPort)));
    status.insert(QStringLiteral("reply_timeout_30003"),
                  QString::number(m_replyLedger.timeoutCount(kMotionPort)));
    status.insert(QStringLiteral("legacy_frames"), QString::number(m_diagnostics.legacyFrames));
    status.insert(QStringLiteral("legacy_client_connected"), !m_legacyClient.isNull());
    status.insert(QStringLiteral("legacy_connections"),
                  QString::number(m_diagnostics.legacyConnections));
    status.insert(QStringLiteral("legacy_disconnects"),
                  QString::number(m_diagnostics.legacyDisconnects));
    status.insert(QStringLiteral("legacy_partial_reads"),
                  QString::number(m_diagnostics.legacyPartialReads));
    status.insert(QStringLiteral("legacy_coalesced_reads"),
                  QString::number(m_diagnostics.legacyCoalescedReads));
    status.insert(QStringLiteral("legacy_parse_failures"),
                  QString::number(m_diagnostics.legacyParseFailures));
    status.insert(QStringLiteral("v2_handshakes"), QString::number(m_diagnostics.v2Handshakes));
    status.insert(QStringLiteral("v2_client_connected"), !m_v2Client.isNull());
    status.insert(QStringLiteral("v2_handshaken"), m_v2Handshaken);
    status.insert(QStringLiteral("v2_connections"), QString::number(m_diagnostics.v2Connections));
    status.insert(QStringLiteral("v2_disconnects"), QString::number(m_diagnostics.v2Disconnects));
    status.insert(QStringLiteral("v2_protocol_rejects"),
                  QString::number(m_diagnostics.v2ProtocolRejects));
    status.insert(QStringLiteral("v2_received_frames"),
                  QString::number(m_diagnostics.v2ReceivedFrames));
    status.insert(QStringLiteral("v2_sent_frames"), QString::number(m_diagnostics.v2SentFrames));
    status.insert(QStringLiteral("v2_state_rate_limited"), QString::number(m_diagnostics.v2StateRateLimited));
    status.insert(QStringLiteral("v2_state_overwrites"),
                  QString::number(m_diagnostics.v2StateOverwrites));
    status.insert(QStringLiteral("v2_send_rejects"),
                  QString::number(m_diagnostics.v2SendRejects));
    status.insert(QStringLiteral("robot_write_rejects"),
                  QString::number(m_diagnostics.robotWriteRejects));
    status.insert(QStringLiteral("stop_count"), QString::number(m_diagnostics.stopCount));
    status.insert(QStringLiteral("session_switches"),
                  QString::number(m_diagnostics.sessionSwitches));
    status.insert(QStringLiteral("action_expired"), QString::number(m_actionGate.expiredCount()));
    status.insert(QStringLiteral("action_replacements"),
                  QString::number(m_actionGate.replacementCount()));
    status.insert(QStringLiteral("port_29999_changed_steady_ns"),
                  QString::number(m_diagnostics.port29999ChangedSteadyNs));
    status.insert(QStringLiteral("port_30003_changed_steady_ns"),
                  QString::number(m_diagnostics.port30003ChangedSteadyNs));
    status.insert(QStringLiteral("port_30004_changed_steady_ns"),
                  QString::number(m_diagnostics.port30004ChangedSteadyNs));
    status.insert(QStringLiteral("twin_subscribed"), m_streamDiagnostics.twinSubscribed);
    status.insert(QStringLiteral("force_subscribed"), m_streamDiagnostics.forceSubscribed);
    status.insert(QStringLiteral("video_subscribed"), m_streamDiagnostics.videoSubscribed);
    status.insert(QStringLiteral("twin_sent"), QString::number(m_streamDiagnostics.twinSent));
    status.insert(QStringLiteral("force_sent"), QString::number(m_streamDiagnostics.forceSent));
    status.insert(QStringLiteral("video_sent"), QString::number(m_streamDiagnostics.videoSent));
    status.insert(QStringLiteral("camera_frame_seq"), QString::number(m_streamDiagnostics.cameraFrameSeq));
    QJsonObject observation=m_streamDiagnostics.cameraObservation;
    const qint64 observationAge=m_streamDiagnostics.cameraLastCaptureSteadyNs>0
        ? (steadyNowNs()-m_streamDiagnostics.cameraLastCaptureSteadyNs)/1000000 : -1;
    observation.insert("age_ms",double(observationAge));
    if(observationAge<0 || observationAge>250) {
        observation=QJsonObject{{"valid",false},{"reason","stale_or_missing"},
            {"age_ms",double(observationAge)},{"observation_only",true},
            {"automatic_retract_enabled",false}};
    }
    status.insert("camera_observation",observation);
    const auto motionProblem=motionBlockReason();
    status.insert(QStringLiteral("motion_ready"),motionProblem.isEmpty());
    status.insert(QStringLiteral("motion_block_reason"),motionProblem);
    status.insert(QStringLiteral("motion_stop_pending"),m_safetyStopPending);
    status.insert(QStringLiteral("motion_stop_epoch"),QString::number(m_motionStopEpoch));
    status.insert(QStringLiteral("motion_last_stop_reason"),m_lastMotionStopReason);
    status.insert(QStringLiteral("camera_last_frame_age_ms"),
                  m_streamDiagnostics.cameraLastCaptureSteadyNs > 0
                      ? static_cast<double>(std::max<qint64>(0, steadyNowNs() -
                                                                  m_streamDiagnostics.cameraLastCaptureSteadyNs)) /
                            1.0e6
                      : 1.0e12);
    status.insert(QStringLiteral("camera_last_bytes"),
                  static_cast<qint64>(m_streamDiagnostics.cameraLastBytes));
    status.insert(QStringLiteral("camera_capture_steady_ns"),
                  QString::number(m_streamDiagnostics.cameraLastCaptureSteadyNs));
    status.insert(QStringLiteral("camera_encoded_steady_ns"),
                  QString::number(m_streamDiagnostics.cameraLastEncodedSteadyNs));
    status.insert(QStringLiteral("camera_send_steady_ns"),
                  QString::number(m_streamDiagnostics.cameraLastSendSteadyNs));
    status.insert(QStringLiteral("camera_width"), m_streamDiagnostics.cameraLastWidth);
    status.insert(QStringLiteral("camera_height"), m_streamDiagnostics.cameraLastHeight);
    status.insert(QStringLiteral("camera_encoding"), m_streamDiagnostics.cameraLastEncoding);
    status.insert(QStringLiteral("camera_capture_failures"),
                  QString::number(m_streamDiagnostics.cameraCaptureFailures));
    status.insert(QStringLiteral("camera_encode_failures"),
                  QString::number(m_streamDiagnostics.cameraEncodeFailures));
    status.insert(QStringLiteral("camera_send_failures"),
                  QString::number(m_streamDiagnostics.cameraSendFailures));
    status.insert(QStringLiteral("camera_drops"), QString::number(m_streamDiagnostics.cameraDrops));
    status.insert(QStringLiteral("gripper_installed"), false);
    status.insert(QStringLiteral("gripper_configured"), false);
    status.insert(QStringLiteral("v2_motion_production_enabled"), kV2MotionProductionEnabled);
    status.insert(QStringLiteral("video_fragmentation_production_enabled"),
                  kVideoFragmentationProductionEnabled);
    return status;
}

void RelayRuntime::publishRelayStatus()
{
    const bool ready = relayReady(relayStatusInput());
    if (m_lastReady && !ready) {
        emit logMessage(QStringLiteral(">> relay_ready=false: port disconnected or valid state older than 500 ms."));
    }
    m_lastReady = ready;
    if (m_v2Client && m_v2Handshaken && m_pushRelayStatus) {
        queueV2Object(enrichedRelayStatus(), false, true);
    }
}

void RelayRuntime::publishHeartbeat()
{
    publishRelayStatus();
}

void RelayRuntime::expireRequests()
{
    if (const auto error = m_legacyFramer.expireIncomplete(steadyNowNs())) {
        ++m_diagnostics.legacyParseFailures;
        queueLegacyBytes(QStringLiteral("ERROR|%1|%2;").arg(error->code, error->detail).toUtf8());
        if (m_legacyClient) m_legacyClient->disconnectFromHost();
    }
    const QVector<PendingRequest> expired = m_replyLedger.expire(steadyNowNs());
    for (const PendingRequest& request : expired) {
        const QString name = commandName(request.command);
        const qint64 timeoutMs = robotReplyTimeoutNs(request.command) / 1000000LL;
        if (request.origin == RequestOrigin::V2 && request.sessionId == m_v2SessionId) {
            QJsonObject error = makeError(
                request.requestId,
                request.sessionId,
                QStringLiteral("robot_reply_timeout"),
                QStringLiteral("command_name=%1,timeout_ms=%2,no controller text reply received within deadline; any late reply will be orphaned")
                    .arg(name)
                    .arg(timeoutMs));
            error.insert(QStringLiteral("command_name"), name);
            error.insert(QStringLiteral("timeout_ms"), timeoutMs);
            queueV2Object(error);
        } else if (request.origin == RequestOrigin::Legacy8888 &&
                   request.connectionGeneration == m_legacyGeneration) {
            queueLegacyBytes(
                QStringLiteral("ERROR|robot_reply_timeout|command=%1,timeout_ms=%2,late reply will be orphaned;")
                    .arg(name)
                    .arg(timeoutMs)
                    .toUtf8());
        }
    }
}

void RelayRuntime::protocolCloseV2(const QString& requestId,
                                   const QString& code,
                                   const QString& detail)
{
    ++m_diagnostics.v2ProtocolRejects;
    queueV2Object(makeError(requestId, m_v2SessionId, code, detail));
    if (m_v2Client) m_v2Client->disconnectFromHost();
}

void RelayRuntime::markPortChanged(int port)
{
    const qint64 now = steadyNowNs();
    if (port == kDashboardPort) m_diagnostics.port29999ChangedSteadyNs = now;
    else if (port == kMotionPort) m_diagnostics.port30003ChangedSteadyNs = now;
    else if (port == kFeedbackPort) m_diagnostics.port30004ChangedSteadyNs = now;
}

void RelayRuntime::emitFeedbackErrorLimited(const ProtocolError& error)
{
    const qint64 now = steadyNowNs();
    if (now - m_lastFeedbackErrorLogNs < 1000 * 1000 * 1000LL) return;
    m_lastFeedbackErrorLogNs = now;
    emit logMessage(QStringLiteral(">> [30004] %1: %2 (high-rate errors are rate-limited)")
                        .arg(error.code, error.detail));
}

} // namespace relay
