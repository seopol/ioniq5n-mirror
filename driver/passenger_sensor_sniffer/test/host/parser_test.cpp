#include "sniffer_parser.h"
#include "sniffer_config.h"
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <vector>

#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (0)

namespace {
using Bytes = std::vector<uint8_t>;
unsigned checks = 0;

template<class T> Bytes frameFor(const T &packet) {
  // ESP-NOW v1 MAC/action/vendor IE envelope. Destination is the real peer,
  // deliberately unrelated to any sniffer MAC; it is an ordinary unicast.
  Bytes frame(39 + sizeof(T), 0);
  frame[0] = 0xD0;
  const uint8_t destination[6] = {2,0,0,0,1,1};
  std::memcpy(frame.data()+4, destination, 6);
  std::memcpy(frame.data()+10, sniffer::PASSENGER_MAC, 6);
  std::memset(frame.data()+16, 0xFF, 6);
  frame[24] = 127;
  frame[25] = frame[34] = 0x18;
  frame[26] = frame[35] = 0xFE;
  frame[27] = frame[36] = 0x34;
  frame[32] = 221;
  frame[33] = static_cast<uint8_t>(5 + sizeof(T));
  frame[37] = 4;
  frame[38] = 1; // ESP-NOW wire version, not the mirror application's version.
  std::memcpy(frame.data()+39, &packet, sizeof(packet));
  return frame;
}
MirrorSyncSampleAck idlePacket() {
  MirrorSyncSampleAck packet{};
  packet.header = {MIRROR_SYNC_MAGIC, MIRROR_SYNC_VERSION, MirrorSyncType::SampleAck,
      0x12345678, 41, 1, MirrorSyncMode::Idle, MIRROR_SYNC_TRANSITION};
  packet.slaveBootId = 0xAABBCCDD;
  packet.sampleSequence = 9001;
  packet.appliedMode = MirrorSyncMode::Recovery;
  packet.validMask = 3;
  packet.horizontalMv = 1800;
  packet.verticalMv = 1650;
  return packet;
}
MirrorSyncSensor activePacket() {
  MirrorSyncSensor packet{};
  packet.header = {MIRROR_SYNC_MAGIC, MIRROR_SYNC_VERSION, MirrorSyncType::Sensor,
      0x12345678, 42, 1, MirrorSyncMode::Active, 0};
  packet.slaveBootId = 0xAABBCCDD;
  packet.sampleSequence = 9002;
  packet.appliedSequence = 42;
  packet.validMask = 3;
  packet.horizontalMv = 1100;
  packet.verticalMv = 2500;
  return packet;
}
sniffer::SensorSample decode(const Bytes &frame) {
  sniffer::SensorSample sample{};
  CHECK(sniffer::decodePassengerFrame(frame.data(),frame.size(),sniffer::PASSENGER_MAC,sample));
  ++checks;
  return sample;
}
void reject(const Bytes &frame) {
  sniffer::SensorSample sample{};
  sample.horizontalMv = 123;
  CHECK(!sniffer::decodePassengerFrame(frame.data(),frame.size(),sniffer::PASSENGER_MAC,sample));
  CHECK(sample.horizontalMv == 123); // Failure cannot publish a partial reading.
  ++checks;
}
}

int main() {
  try {
    const Bytes idle = frameFor(idlePacket());
    auto sample = decode(idle);
    CHECK(sample.horizontalMv==1800 && sample.verticalMv==1650 && sample.validMask==3);
    CHECK(sample.mode==MirrorSyncMode::Idle && sample.sequence==9001);
    CHECK(sample.sessionId==0x12345678 && sample.bootId==0xAABBCCDD);
    // Independently check the deployed little-endian field offsets.
    CHECK(idle[39+40]==0x08 && idle[39+41]==0x07);
    CHECK(idle[39+42]==0x72 && idle[39+43]==0x06);

    const Bytes active = frameFor(activePacket());
    sample = decode(active);
    CHECK(sample.horizontalMv==1100 && sample.verticalMv==2500 && sample.sequence==9002);
    CHECK(sample.mode==MirrorSyncMode::Active);
    CHECK(active[39+32]==0x4C && active[39+33]==0x04);
    CHECK(active[39+34]==0xC4 && active[39+35]==0x09);

    auto ack = idlePacket();
    ack.header.mode = MirrorSyncMode::Active;
    CHECK(decode(frameFor(ack)).mode==MirrorSyncMode::Active);
    ack.horizontalMv=0; ack.verticalMv=65535;
    sample=decode(frameFor(ack));
    CHECK(sample.horizontalMv==0 && sample.verticalMv==65535); // Never hide/clamp bad voltages.
    ack.validMask=0;
    CHECK(decode(frameFor(ack)).validMask==0);

    // Retransmitted 802.11 frames are allowed here; ADC identities deduplicate later.
    Bytes retry=idle; retry[1] |= 0x08;
    CHECK(decode(retry).sequence==9001);

    // Every truncated MAC/action/body prefix must be rejected without overreading.
    for(const auto *full:{&idle,&active})
      for(size_t length=0;length<full->size();++length)
        reject(Bytes(full->begin(),full->begin()+length));

    for(size_t offset:{0U,10U,24U,25U,34U,37U,38U}) {
      Bytes corrupt=idle; corrupt[offset]^=0x01; reject(corrupt);
    }
    for(uint8_t flags:{0x01,0x02,0x04,0x40,0x80}) {
      Bytes corrupt=idle; corrupt[1]|=flags; reject(corrupt);
    }
    Bytes fragment=idle; fragment[22]=1; reject(fragment);
    Bytes oversized=idle; oversized[33]=255; reject(oversized);
    Bytes tooSmall=idle; tooSmall[33]=4; reject(tooSmall);
    sniffer::SensorSample ignored{};
    CHECK(!sniffer::decodePassengerFrame(nullptr,100,sniffer::PASSENGER_MAC,ignored));
    CHECK(!sniffer::decodePassengerFrame(idle.data(),idle.size(),nullptr,ignored));

    ack=idlePacket(); ack.header.protocolVersion=1; reject(frameFor(ack));
    ack=idlePacket(); ack.header.magic=0; reject(frameFor(ack));
    ack=idlePacket(); ack.header.sessionId=0; reject(frameFor(ack));
    ack=idlePacket(); ack.slaveBootId=0; reject(frameFor(ack));
    ack=idlePacket(); ack.validMask=4; reject(frameFor(ack));
    ack=idlePacket(); ack.header.mode=MirrorSyncMode::Ap; reject(frameFor(ack));
    ack=idlePacket(); ack.header.messageType=MirrorSyncType::CommitAck; reject(frameFor(ack));
    auto sensor=activePacket(); sensor.reserved[1]=1; reject(frameFor(sensor));
    sensor=activePacket(); sensor.appliedSequence=40; reject(frameFor(sensor));
    sensor=activePacket(); sensor.header.flags=1; reject(frameFor(sensor));

    // Other vendor IEs may precede the ESP-NOW IE; parse lengths rather than magic scanning.
    Bytes extra=idle;
    extra.insert(extra.begin()+32,{1,1,0});
    CHECK(decode(extra).verticalMv==1650);
    Bytes unrelated=idle; unrelated[32]=1; reject(unrelated);

    sniffer::SampleTracker tracker;
    sample=decode(idle);
    CHECK(tracker.accept(sample));
    CHECK(!tracker.accept(sample));
    sample.horizontalMv=2000; CHECK(!tracker.accept(sample));
    ++sample.sequence; CHECK(tracker.accept(sample));
    ++sample.sequence; CHECK(tracker.accept(sample)); // Fresh identical voltage is still fresh.
    --sample.sequence; CHECK(!tracker.accept(sample));
    ++sample.bootId; sample.sequence=1; CHECK(tracker.accept(sample));
    ++sample.sessionId; sample.sequence=0; CHECK(tracker.accept(sample));

    sniffer::SampleTracker wrap;
    sample.sequence=0xFFFFFFFEU; CHECK(wrap.accept(sample));
    sample.sequence=0xFFFFFFFFU; CHECK(wrap.accept(sample));
    sample.sequence=0; CHECK(wrap.accept(sample));
    sample.sequence=1; CHECK(wrap.accept(sample));
    sample.sequence=0xFFFFFFFFU; CHECK(!wrap.accept(sample));
    std::cout << "PASS " << checks << " frame checks; Idle/Active mV, unicast, malformed lengths, source filter, retries, sequence wrap\n";
    return 0;
  } catch(const std::exception &error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
