#include <unity.h>
#include <iostream>
#include <string>
#include <cmath>
#include <cstring>
#include <cfloat>
#include <climits>
#include <cstdint>

#include "core/ModbusCodec.hpp"

// Helper function to compare two Modbus frames
bool compareFrames(const Modbus::Frame& f1, const Modbus::Frame& f2) {
    using namespace Modbus;

    // 1) RESPONSES READ_COILS & READ_DISCRETE_INPUTS (bit-mask + padding)
    if (f1.type==RESPONSE &&
       (f1.fc==READ_COILS || f1.fc==READ_DISCRETE_INPUTS)) 
    {
        // On compare uniquement jusqu'à regCount bits
        for (size_t i=0; i<f1.regCount; ++i) 
            if (f1.getCoil(i) != f2.getCoil(i)) return false;
        return f1.type==f2.type && f1.fc==f2.fc && f1.slaveId==f2.slaveId;
    }

    // 2) RESPONSES READ_HOLDING_REGISTERS & READ_INPUT_REGISTERS (juste data)
    if (f1.type==RESPONSE &&
       (f1.fc==READ_HOLDING_REGISTERS || f1.fc==READ_INPUT_REGISTERS))
    {
        if (f1.type!=f2.type || f1.fc!=f2.fc || f1.slaveId!=f2.slaveId) return false;
        if (f1.regCount!=f2.regCount) return false;
        for (size_t i=0; i<f1.regCount; ++i)
            if (f1.getRegister(i)!=f2.getRegister(i)) return false;
        return true;
    }

    // 3) SPECIAL CASE WRITE_SINGLE (coil & register), request *and* response
    if ((f1.fc==WRITE_COIL || f1.fc==WRITE_REGISTER) &&
        (f1.type==REQUEST || f1.type==RESPONSE))
    {
        if (f1.type    != f2.type)          return false;
        if (f1.fc      != f2.fc)            return false;
        if (f1.slaveId != f2.slaveId)       return false;
        if (f1.regAddress!= f2.regAddress)  return false;
        if (f1.exceptionCode!=f2.exceptionCode) return false;
        if (f1.regCount!= f2.regCount)    return false;
        // Pour un write single, on ne compare que la première valeur
        if (f1.getRegister(0)!=f2.getRegister(0))     return false;
        return true;
    }

    // 4) CAS GÉNÉRIQUE (tout le reste : read-requests, exceptions, multi-write, etc.)
    if (f1.type          != f2.type)           return false;
    if (f1.fc            != f2.fc)             return false;
    if (f1.slaveId       != f2.slaveId)        return false;
    if (f1.regAddress    != f2.regAddress)     return false;
    if (f1.regCount      != f2.regCount)       return false;
    if (f1.exceptionCode != f2.exceptionCode)  return false;
    
    // On compare les données jusqu'à regCount
    for (size_t i=0; i<f1.regCount; ++i)
        if (f1.getRegister(i)!=f2.getRegister(i))      return false;

    return true;
}





// Helper function to print frame details for debugging
void printFrame(const Modbus::Frame& frame, const char* prefix = "") {
    std::cout << prefix << "Frame details:" << std::endl;
    std::cout << prefix << "  Type: " << Modbus::toString(frame.type) << std::endl;
    std::cout << prefix << "  FC: " << Modbus::toString(frame.fc) << std::endl;
    std::cout << prefix << "  SlaveID: " << (int)frame.slaveId << std::endl;
    std::cout << prefix << "  RegAddr: " << frame.regAddress << std::endl;
    std::cout << prefix << "  RegCount: " << frame.regCount << std::endl;
    std::cout << prefix << "  Data: [";
    for (size_t i = 0; i < frame.regCount && i < frame.data.size(); i++) {  // ✅ CORRIGÉ
        if (i > 0) std::cout << ", ";
        std::cout << frame.data[i];
    }
    std::cout << "]" << std::endl;
    std::cout << prefix << "  Exception: " << Modbus::toString(frame.exceptionCode) << std::endl;
}

// Structure de description d'un cas
struct Case {
    Modbus::MsgType     type;
    Modbus::FunctionCode fc;
    uint8_t             slaveId;
    uint16_t            regAddress;
    uint16_t            regCount;
    bool                isException;    // true => response with exception
};

// Génère dynamiquement le contenu de .data et .exceptionCode
Modbus::Frame makeFrame(const Case& C) {
    using namespace Modbus;
    Frame F;
    F.type        = C.type;
    F.fc          = C.fc;
    F.slaveId     = C.slaveId;
    F.regAddress  = C.regAddress;
    F.regCount    = C.regCount;
    if (C.type == RESPONSE && C.isException) {
        F.exceptionCode = ILLEGAL_FUNCTION; // tu peux varier selon C.fc
        return F;
    }
    F.exceptionCode = NULL_EXCEPTION;
    F.clearData(false);  // On s'assure que data est propre

    // Remplissage des data
    if (C.type == REQUEST) {
        switch (C.fc) {
          case WRITE_COIL:
            F.data = Modbus::packCoils({true});  // ON value for coil
            break;
          case WRITE_REGISTER:
            F.data[0] = C.regAddress;  // Echo value
            break;
          case WRITE_MULTIPLE_COILS:
            {
                std::vector<bool> coils(C.regCount);
                for (int i = 0; i < C.regCount; ++i) coils[i] = (i%2) != 0;
                F.data = Modbus::packCoils(coils);
            }
            break;
          case WRITE_MULTIPLE_REGISTERS:
            for (int i = 0; i < C.regCount; ++i)
                F.data[i] = C.regAddress + i;
            break;
          default: /* read requests no data */ break;
        }
    } else { // RESPONSE non-exception
        switch (C.fc) {
          case READ_COILS:
          case READ_DISCRETE_INPUTS:
            {
                std::vector<bool> coils(C.regCount);
                for (int i = 0; i < C.regCount; ++i) coils[i] = (i%2) != 0;
                F.data = Modbus::packCoils(coils);
            }
            break;
          case READ_HOLDING_REGISTERS:
          case READ_INPUT_REGISTERS:
            for (int i = 0; i < C.regCount; ++i)
                F.data[i] = C.regAddress + i;
            break;
          case WRITE_COIL:
            F.data = Modbus::packCoils({true});  // ON value for coil
            break;
          case WRITE_REGISTER:
            F.data[0] = F.regAddress;  // Echo value
            break;
          case WRITE_MULTIPLE_COILS:
          case WRITE_MULTIPLE_REGISTERS:
            // response only echo addr+count
            break;
          default: break;
        }
    }
    return F;
}

void test_codec_rtu() {
    using namespace Modbus;
    using namespace ModbusCodec;  // Ajout du namespace ModbusCodec
    // Liste brute de quelques combinaisons (à compléter)
    std::vector<Case> cases;
    auto addCases = [&](MsgType t, FunctionCode fc, std::initializer_list<uint16_t> counts){
        for (uint8_t sid : {1, 0, 255}) {
          for (uint16_t addr : {0, 1, 100}) {
            for (auto cnt : counts) {
                // Validité
                bool validSid = ModbusCodec::isValidSlaveId(sid, fc, t);
                bool validCnt = ModbusCodec::isValidRegisterCount(cnt, (uint8_t)fc, t);
                
                if (t == REQUEST) {
                    // Request valide
                    if (validSid && validCnt)
                        cases.push_back({t,fc,sid,addr,cnt,false});
                    // Request invalide avec ID invalide
                    if (!validSid)
                        cases.push_back({t,fc,sid,addr,cnt,false});
                } else { // RESPONSE
                    // Pour les réponses, on n'ajoute que les cas avec ID valide
                    if (validSid && validCnt) {
                        cases.push_back({t,fc,sid,addr,cnt,false});
                        // Response exception (seulement pour les IDs valides)
                        cases.push_back({t,fc,sid,addr,cnt,true});
                    }
                }
            }
          }
        }
    };

    // Pour chaque FC on choisit des regCount pertinents
    addCases(REQUEST,  READ_COILS,            {1,5,10});
    addCases(RESPONSE, READ_COILS,            {1,5,10});
    addCases(REQUEST,  READ_DISCRETE_INPUTS,  {1,5,10});
    addCases(RESPONSE, READ_DISCRETE_INPUTS,  {1,5,10});
    addCases(REQUEST,  READ_HOLDING_REGISTERS,{1,5,10});
    addCases(RESPONSE, READ_HOLDING_REGISTERS,{1,5,10});
    addCases(REQUEST,  READ_INPUT_REGISTERS,  {1,5,10});
    addCases(RESPONSE, READ_INPUT_REGISTERS,  {1,5,10});
    addCases(REQUEST,  WRITE_COIL,           {1});
    addCases(RESPONSE, WRITE_COIL,           {1});
    addCases(REQUEST,  WRITE_REGISTER,       {1});
    addCases(RESPONSE, WRITE_REGISTER,       {1});
    addCases(REQUEST,  WRITE_MULTIPLE_COILS, {1,5,10});
    addCases(RESPONSE, WRITE_MULTIPLE_COILS, {1,5,10});
    addCases(REQUEST,  WRITE_MULTIPLE_REGISTERS,{1,5,10});
    addCases(RESPONSE, WRITE_MULTIPLE_REGISTERS,{1,5,10});

    // ==== 1) CAS LIMITES RTU ====
    // regCount = 0 (invalid)
    cases.push_back({REQUEST, READ_COILS, 1, 0, 0, false});
    // regCount = MAX_COILS_READ (valid) / +1 (invalid)
    cases.push_back({REQUEST, READ_COILS, 1, 0, MAX_COILS_READ, false});
    cases.push_back({REQUEST, READ_COILS, 1, 0, uint16_t(MAX_COILS_READ+1), false});
    // regCount = MAX_REGISTERS_READ (valid) / +1 (invalid)
    cases.push_back({REQUEST, READ_HOLDING_REGISTERS, 1, 0, MAX_REGISTERS_READ, false});
    cases.push_back({REQUEST, READ_HOLDING_REGISTERS, 1, 0, uint16_t(MAX_REGISTERS_READ+1), false});
    // regAddress = 0xFFFF (borne haute)
    cases.push_back({REQUEST, READ_INPUT_REGISTERS, 1, 0xFFFF, 1, false});

    // ==== 2) BROADCAST EN RÉPONSE (doit échouer) ====
    cases.push_back({RESPONSE, READ_HOLDING_REGISTERS, 0, 0, 1, false});
    cases.push_back({RESPONSE, WRITE_COIL,             255, 0, 1, false});

    // ==== 3) EXCEPTIONS VARIÉES ====
    {
        // ILLEGAL_DATA_ADDRESS
        Frame F;
        F.type          = RESPONSE;
        F.fc            = READ_HOLDING_REGISTERS;
        F.slaveId       = 1;
        F.regAddress    = 0;
        F.regCount      = 5;
        F.exceptionCode = ILLEGAL_DATA_ADDRESS;
        uint8_t _raw[256];
        ByteBuffer raw(_raw, sizeof(_raw));
        // encode
        auto r1 = ModbusCodec::RTU::encode(F, raw);
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r1, "encode exception ILLEGAL_DATA_ADDRESS");
        // decode
        Frame D;
        auto r2 = ModbusCodec::RTU::decode(raw, D, RESPONSE);
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r2, "decode exception ILLEGAL_DATA_ADDRESS");
        TEST_ASSERT_EQUAL_MESSAGE(F.exceptionCode, D.exceptionCode, "exceptionCode preserved");
    }
    {
        // SLAVE_DEVICE_BUSY
        Frame F = makeFrame(Case{RESPONSE, WRITE_REGISTER, 1, 1, 1, true});
        F.exceptionCode = SLAVE_DEVICE_BUSY;
        uint8_t _raw[256];
        ByteBuffer raw(_raw, sizeof(_raw));
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS,
            ModbusCodec::RTU::encode(F, raw),
            "encode exception SLAVE_DEVICE_BUSY");
    }

    // ==== 4) FUNCTION CODE INVALIDE ====
    {
        Frame F;
        F.type       = REQUEST;
        F.fc         = static_cast<Modbus::FunctionCode>(0x99);
        F.slaveId    = 1;
        F.regAddress = 0;
        F.regCount   = 1;
        uint8_t _raw[256];
        ByteBuffer raw(_raw, sizeof(_raw));
        auto r = ModbusCodec::RTU::encode(F, raw);
        TEST_ASSERT_NOT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r, "encode invalid function code");
    }

    // ==== 5) BORNES MAXIMALES MULTI-WRITE ====
    {
        // Test MAX_COILS_WRITE
        cases.push_back({REQUEST, WRITE_MULTIPLE_COILS, 1, 0, MAX_COILS_WRITE, false});
        cases.push_back({REQUEST, WRITE_MULTIPLE_COILS, 1, 0, uint16_t(MAX_COILS_WRITE+1), false});
        
        // Test MAX_REGISTERS_WRITE
        cases.push_back({REQUEST, WRITE_MULTIPLE_REGISTERS, 1, 0, MAX_REGISTERS_WRITE, false});
        cases.push_back({REQUEST, WRITE_MULTIPLE_REGISTERS, 1, 0, uint16_t(MAX_REGISTERS_WRITE+1), false});
        
        // Test regCount = 0 en multi-write
        cases.push_back({REQUEST, WRITE_MULTIPLE_COILS, 1, 0, 0, false});
        cases.push_back({REQUEST, WRITE_MULTIPLE_REGISTERS, 1, 0, 0, false});
    }

    // ==== 6) PDU MAL FORMÉES ====
    {
        // Test byteCount incorrect pour WRITE_MULTIPLE_COILS
        Frame F = makeFrame(Case{REQUEST, WRITE_MULTIPLE_COILS, 1, 0, 16, false});
        uint8_t _raw[256];
        ByteBuffer raw(_raw, sizeof(_raw));
        ModbusCodec::RTU::encode(F, raw);
        // Corrompre le byteCount (trop petit)
        raw.write_at(6, raw[6]-1); // Le byteCount est à l'index 6 dans la trame RTU
        raw.resize(raw.size()-2);
        ModbusCodec::RTU::appendCRC(raw);
        Frame D;
        auto r = ModbusCodec::RTU::decode(raw, D, REQUEST);
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_LEN, r, "should fail on invalid byte count (too small)");

        // Corrompre le byteCount (trop grand)
        raw.write_at(6, raw[6]+2);
        raw.resize(raw.size()-2);
        ModbusCodec::RTU::appendCRC(raw);
        r = ModbusCodec::RTU::decode(raw, D, REQUEST);
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_LEN, r, "should fail on invalid byte count (too large)");

        // Tronquer le payload d'un write-register
        F = makeFrame(Case{REQUEST, WRITE_REGISTER, 1, 0, 1, false});
        raw.clear();
        ModbusCodec::RTU::encode(F, raw);
        raw.resize(raw.size()-3); // Enlever le CRC + 1 octet
        ModbusCodec::RTU::appendCRC(raw); // Remettre le CRC
        r = ModbusCodec::RTU::decode(raw, D, REQUEST);
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_LEN, r, "should fail on truncated write-register payload");
    }

    // ==== 7) RÉPONSES MULTI-WRITE ====
    {
        // Vérifier que les réponses WRITE_MULTIPLE ne contiennent que address+count
        Frame F = makeFrame(Case{RESPONSE, WRITE_MULTIPLE_COILS, 1, 0x1234, 5, false});
        uint8_t _raw[256];
        ByteBuffer raw(_raw, sizeof(_raw));
        ModbusCodec::RTU::encode(F, raw);
        // La trame RTU doit faire exactement 8 octets:
        // slaveId(1) + fc(1) + addr(2) + count(2) + crc(2)
        TEST_ASSERT_EQUAL_MESSAGE(8, raw.size(), "WRITE_MULTIPLE_COILS response size check");

        F = makeFrame(Case{RESPONSE, WRITE_MULTIPLE_REGISTERS, 1, 0x1234, 5, false});
        raw.clear();
        ModbusCodec::RTU::encode(F, raw);
        TEST_ASSERT_EQUAL_MESSAGE(8, raw.size(), "WRITE_MULTIPLE_REGISTERS response size check");
    }

    // ==== 7b) RÉPONSE MULTI-WRITE REGCOUNT TROP GRAND ====
    {
        Frame F = makeFrame(Case{RESPONSE, WRITE_MULTIPLE_COILS,     1, 0, uint16_t(MAX_COILS_WRITE+1), false});
        uint8_t _raw[256];
        ByteBuffer raw(_raw, sizeof(_raw));
        auto r = ModbusCodec::RTU::encode(F, raw);
        TEST_ASSERT_NOT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r,
            "response WRITE_MULTIPLE_COILS should fail on regCount > MAX_COILS_WRITE");

        F = makeFrame(Case{RESPONSE, WRITE_MULTIPLE_REGISTERS, 1, 0, uint16_t(MAX_REGISTERS_WRITE+1), false});
        raw.clear();
        r = ModbusCodec::RTU::encode(F, raw);
        TEST_ASSERT_NOT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r,
            "response WRITE_MULTIPLE_REGISTERS should fail on regCount > MAX_REGISTERS_WRITE");
    }

    // ==== 8) FLUX CRC CORROMPU ====
    {
        Frame F = makeFrame(Case{REQUEST, READ_HOLDING_REGISTERS, 1, 0, 1, false});
        uint8_t _raw[256];
        ByteBuffer raw(_raw, sizeof(_raw));
        ModbusCodec::RTU::encode(F, raw);
        // Corrompre le CRC
        raw.write_at(raw.size()-1, raw[raw.size()-1] ^ 0xFF);
        Frame D;
        auto r = ModbusCodec::RTU::decode(raw, D, REQUEST);
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_CRC, r, "should fail on invalid CRC");
    }

    // ==== 9) BROADCAST WRITE-MULTIPLES ====
    {
        // Test broadcast response pour WRITE_MULTIPLE_COILS
        cases.push_back({RESPONSE, WRITE_MULTIPLE_COILS, 0, 0, 1, false});
        cases.push_back({RESPONSE, WRITE_MULTIPLE_COILS, 255, 0, 1, false});
        
        // Test broadcast response pour WRITE_MULTIPLE_REGISTERS
        cases.push_back({RESPONSE, WRITE_MULTIPLE_REGISTERS, 0, 0, 1, false});
        cases.push_back({RESPONSE, WRITE_MULTIPLE_REGISTERS, 255, 0, 1, false});
    }

    // ==== 10) CAS LIMITES RTU SUPPLÉMENTAIRES ====
    {
        // 1) Décodage de trames trop courtes ou trop longues
        {
            // Trame trop courte (3 octets)
            uint8_t _shortFrame[3] = {0x01, 0x03, 0x00};
            ByteBuffer shortFrame(_shortFrame, sizeof(_shortFrame));
            Frame D;
            auto r = ModbusCodec::RTU::decode(shortFrame, D, REQUEST);
            TEST_ASSERT_NOT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r, "should fail on invalid frame length");

            // Trame trop longue (257 octets)
            uint8_t _longFrame[257];
            ByteBuffer longFrame(_longFrame, sizeof(_longFrame));
            r = ModbusCodec::RTU::decode(longFrame, D, REQUEST);
            TEST_ASSERT_NOT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r, "should fail on invalid frame length");
        }

        // 2) Broadcast ID invalide en lecture
        {
            Frame F = makeFrame(Case{REQUEST, READ_COILS, 1, 0, 1, false});
            uint8_t _raw[256];
            ByteBuffer raw(_raw, sizeof(_raw));
            ModbusCodec::RTU::encode(F, raw);
            raw.write_at(0, 0); // Écraser avec broadcast ID
            // Retirer le CRC
            raw.resize(raw.size()-2);
            // Ajouter le CRC recalculé
            ModbusCodec::RTU::appendCRC(raw);
            Frame D;
            auto r = ModbusCodec::RTU::decode(raw, D, REQUEST);
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_SLAVEID, r, "should fail on broadcast read request");
        }

        // 3) Exception dans une requête
        {
            Frame F = makeFrame(Case{REQUEST, READ_COILS, 1, 0, 1, false});
            F.exceptionCode = ILLEGAL_FUNCTION;
            uint8_t _raw[256];
            ByteBuffer raw(_raw, sizeof(_raw));
            auto r = ModbusCodec::RTU::encode(F, raw);
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_EXCEPTION, r, "should fail on request with exception");
        }

        // 4) Type de message invalide
        {
            Frame F = makeFrame(Case{REQUEST, READ_COILS, 1, 0, 1, false});
            uint8_t _raw[256];
            ByteBuffer raw(_raw, sizeof(_raw));
            ModbusCodec::RTU::encode(F, raw);
            Frame D;
            auto r = ModbusCodec::RTU::decode(raw, D, NULL_MSG);
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_TYPE, r, "should fail on invalid message type");
        }

        // 5) Function code invalide en décodage
        {
            Frame F = makeFrame(Case{REQUEST, READ_COILS, 1, 0, 1, false});
            uint8_t _raw[256];
            ByteBuffer raw(_raw, sizeof(_raw));
            ModbusCodec::RTU::encode(F, raw);
            raw.write_at(1, 0x99); // FC invalide
            // Retirer le CRC
            raw.resize(raw.size()-2);
            // Ajouter le CRC recalculé
            ModbusCodec::RTU::appendCRC(raw);
            Frame D;
            auto r = ModbusCodec::RTU::decode(raw, D, REQUEST);
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_FC, r, "should fail on invalid function code");
        }

        // 6) Slave ID hors plage
        {
            Frame F = makeFrame(Case{REQUEST, WRITE_COIL, 1, 0, 1, false});
            F.slaveId = 248; // > MAX_SLAVE_ID
            uint8_t _raw[256];
            ByteBuffer raw(_raw, sizeof(_raw));
            auto r = ModbusCodec::RTU::encode(F, raw);
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_SLAVEID, r, "should fail on slave ID > 247");
        }

        // 7) Single write invalide : regCount = 0
        {
            Frame F;
            F.type = REQUEST;
            F.fc = WRITE_COIL;
            F.slaveId = 1;
            F.regAddress = 0;
            F.regCount = 0;
            F.clearData(false);  // Utilisation de clearData() au lieu de clear()
            uint8_t _raw[256];
            ByteBuffer raw(_raw, sizeof(_raw));
            auto r = ModbusCodec::RTU::encode(F, raw);
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_REG_COUNT, r, "should fail on regCount=0 for WRITE_COIL");
        }

        // 7bis) Single write invalide : regCount = 2
        {
            Frame F;
            F.type = REQUEST;
            F.fc = WRITE_COIL;
            F.slaveId = 1;
            F.regAddress = 0;
            F.regCount = 2;
            F.clearData(false);  // Utilisation de clearData() au lieu de clear()
            uint8_t _raw[256];
            ByteBuffer raw(_raw, sizeof(_raw));
            auto r = ModbusCodec::RTU::encode(F, raw);
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_REG_COUNT, r, "should fail on regCount>1 for WRITE_COIL");
        }

        // 8) Alignement pile/bit-packing
        {
            // Test avec 8 coils (1 octet plein)
            Frame F = makeFrame(Case{RESPONSE, READ_COILS, 1, 0, 8, false});
            uint8_t _raw[256];
            ByteBuffer raw(_raw, sizeof(_raw));
            ModbusCodec::RTU::encode(F, raw);
            Frame D8;
            ModbusCodec::RTU::decode(raw, D8, RESPONSE);
            TEST_ASSERT_TRUE_MESSAGE(compareFrames(F, D8), "round-trip 8 coils");

            // Test avec 9 coils (1 octet + 1 bit)
            F = makeFrame(Case{RESPONSE, READ_COILS, 1, 0, 9, false});
            raw.clear();
            ModbusCodec::RTU::encode(F, raw);
            Frame D9;
            ModbusCodec::RTU::decode(raw, D9, RESPONSE);
            TEST_ASSERT_TRUE_MESSAGE(compareFrames(F, D9), "round-trip 9 coils");
            
            // Vérifier qu'on obtient exactement 16 coils (2 octets)
            std::vector<bool> coils = D9.getCoils();
            TEST_ASSERT_EQUAL_MESSAGE(16, coils.size(), "should have exactly 16 coils");
            // Vérifier que les bits au-delà de regCount sont à 0
            for (size_t i = 9; i < 16; i++) {
                TEST_ASSERT_FALSE_MESSAGE(D9.getCoil(i), "bits beyond regCount should be 0");
            }
        }
    }

    // Itération
    for (auto& C : cases) {
        Frame A = makeFrame(C);
        // RTU
        {
          uint8_t _raw[256];
          ByteBuffer raw(_raw, sizeof(_raw));
          // Ajout des logs détaillés avant l'encodage
          std::cout << "\n=== Test RTU pour Frame ===" << std::endl;
          std::cout << "Type: " << Modbus::toString(C.type) << std::endl;
          std::cout << "FC: " << Modbus::toString(C.fc) << " (0x" << std::hex << (int)C.fc << ")" << std::endl;
          std::cout << "SlaveID: " << std::dec << (int)C.slaveId << std::endl;
          std::cout << "RegAddr: " << C.regAddress << std::endl;
          std::cout << "RegCount: " << C.regCount << std::endl;
          std::cout << "IsException: " << (C.isException ? "true" : "false") << std::endl;
          
          ModbusCodec::Result r = ModbusCodec::RTU::encode(A, raw);
          if (r != ModbusCodec::SUCCESS) {
              std::cout << "RTU encode failed with result: " << r << std::endl;
          }
          
          if (C.type==REQUEST && !ModbusCodec::isValidSlaveId(C.slaveId,(uint8_t)C.fc,C.type))
              TEST_ASSERT_NOT_EQUAL_MESSAGE(ModbusCodec::SUCCESS,r,"should fail bad slaveId");
          else if (C.type==REQUEST && !ModbusCodec::isValidRegisterCount(C.regCount,(uint8_t)C.fc,C.type))
              TEST_ASSERT_NOT_EQUAL_MESSAGE(ModbusCodec::SUCCESS,r,"should fail bad regCount");
          else if (C.type==RESPONSE && (C.slaveId == 0 || C.slaveId == 255))
              TEST_ASSERT_NOT_EQUAL_MESSAGE(ModbusCodec::SUCCESS,r,"should fail broadcast response");
          else {
              TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS,r,"RTU encode");
              Frame B; auto rd = ModbusCodec::RTU::decode(raw,B,C.type);
              // exception vs normal
              if (C.isException) {
                  TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, rd,"exception responses decode OK");
                  TEST_ASSERT_EQUAL_MESSAGE(A.exceptionCode,B.exceptionCode,"exceptionCode");
              } else {
                  TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, rd,"RTU decode");
                  if (rd == SUCCESS && !C.isException && !compareFrames(A,B)) {
                        std::cout << "== Échec round-trip RTU pour FC=" 
                                << Modbus::toString(A.fc) 
                                << " Type=" << Modbus::toString(A.type)
                                << " SlaveID=" << int(A.slaveId) 
                                << " RegCount=" << A.regCount 
                                << " RegAddr=" << A.regAddress 
                                << " ===\n";
                        printFrame(A, " A: ");
                        printFrame(B, " B: ");
                        std::cout << " raw: ";
                        for (auto b: raw) printf("%02X ", b);
                        std::cout << "\n\n";
                  }
                  TEST_ASSERT_TRUE_MESSAGE(compareFrames(A,B),"round-trip RTU");
              }
          }
        }
    }
}

void test_codec_tcp() {
    using namespace Modbus;
    using namespace ModbusCodec;

    std::cout << "\n=== DÉBUT DES TESTS TCP ===\n" << std::endl;

    // Liste des cas de test (réutilisation de la structure Case)
    std::vector<Case> cases;
    auto addCases = [&](MsgType t, FunctionCode fc, std::initializer_list<uint16_t> counts){
        for (uint8_t sid : {1, 0, 255}) {
            for (uint16_t addr : {0, 1, 100}) {
                for (auto cnt : counts) {
                    // Validité
                    bool validSid = ModbusCodec::isValidSlaveId(sid, fc, t);
                    bool validCnt = ModbusCodec::isValidRegisterCount(cnt, (uint8_t)fc, t);
                    
                    if (t == REQUEST) {
                        // Request valide
                        if (validSid && validCnt)
                            cases.push_back({t,fc,sid,addr,cnt,false});
                        // Request invalide avec ID invalide
                        if (!validSid)
                            cases.push_back({t,fc,sid,addr,cnt,false});
                    } else { // RESPONSE
                        // Pour les réponses, on n'ajoute que les cas avec ID valide
                        if (validSid && validCnt) {
                            cases.push_back({t,fc,sid,addr,cnt,false});
                            // Response exception (seulement pour les IDs valides)
                            cases.push_back({t,fc,sid,addr,cnt,true});
                        }
                    }
                }
            }
        }
    };

    // Ajout des cas de test (même que RTU)
    addCases(REQUEST,  READ_COILS,            {1,5,10});
    addCases(RESPONSE, READ_COILS,            {1,5,10});
    addCases(REQUEST,  READ_DISCRETE_INPUTS,  {1,5,10});
    addCases(RESPONSE, READ_DISCRETE_INPUTS,  {1,5,10});
    addCases(REQUEST,  READ_HOLDING_REGISTERS,{1,5,10});
    addCases(RESPONSE, READ_HOLDING_REGISTERS,{1,5,10});
    addCases(REQUEST,  READ_INPUT_REGISTERS,  {1,5,10});
    addCases(RESPONSE, READ_INPUT_REGISTERS,  {1,5,10});
    addCases(REQUEST,  WRITE_COIL,           {1});
    addCases(RESPONSE, WRITE_COIL,           {1});
    addCases(REQUEST,  WRITE_REGISTER,       {1});
    addCases(RESPONSE, WRITE_REGISTER,       {1});
    addCases(REQUEST,  WRITE_MULTIPLE_COILS, {1,5,10});
    addCases(RESPONSE, WRITE_MULTIPLE_COILS, {1,5,10});
    addCases(REQUEST,  WRITE_MULTIPLE_REGISTERS,{1,5,10});
    addCases(RESPONSE, WRITE_MULTIPLE_REGISTERS,{1,5,10});

    // ==== 1) CAS LIMITES MBAP ====
    {
        // Test avec protocol ID invalide
        Frame F = makeFrame(Case{REQUEST, READ_COILS, 1, 0, 1, false});
        uint8_t _raw[256];
        ByteBuffer raw(_raw, sizeof(_raw));
        uint16_t txnId = 0x1234;
        ModbusCodec::TCP::encode(F, raw, txnId);
        raw.write_at(2, 0x12); // Corrompre le protocol ID
        raw.write_at(3, 0x34);
        Frame D;
        auto r = ModbusCodec::TCP::decode(raw, D, REQUEST);
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_MBAP_PROTOCOL_ID, r, "should fail on invalid protocol ID");

        // Test avec length invalide
        F = makeFrame(Case{REQUEST, READ_COILS, 1, 0, 1, false});
        raw.clear();
        ModbusCodec::TCP::encode(F, raw, txnId);
        raw.write_at(4, 0xFF); // Corrompre la longueur
        raw.write_at(5, 0xFF);
        r = ModbusCodec::TCP::decode(raw, D, REQUEST);
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_MBAP_LEN, r, "should fail on invalid MBAP length");
    }

    // ==== 2) TRANSACTION ID ====
    {
        // Test de préservation du transaction ID
        Frame F = makeFrame(Case{REQUEST, READ_COILS, 1, 0, 1, false});
        uint8_t _raw[256];
        ByteBuffer raw(_raw, sizeof(_raw));
        uint16_t txnId = 0x1234;
        ModbusCodec::TCP::encode(F, raw, txnId);
        uint16_t receivedTxnId = (raw[0] << 8) | raw[1];
        TEST_ASSERT_EQUAL_MESSAGE(txnId, receivedTxnId, "transaction ID should be preserved");
    }

    // ==== 3) TAILLE MINIMALE/MAXIMALE ====
    {
        // Test trame trop courte
        uint8_t _shortFrame[ModbusCodec::TCP::MIN_FRAME_SIZE - 1];
        ByteBuffer shortFrame(_shortFrame, sizeof(_shortFrame));
        Frame D;
        auto r = ModbusCodec::TCP::decode(shortFrame, D, REQUEST);
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_LEN, r, "should fail on too short frame");

        // Test trame trop longue
        uint8_t _longFrame[ModbusCodec::TCP::MAX_FRAME_SIZE + 1];
        ByteBuffer longFrame(_longFrame, sizeof(_longFrame));
        r = ModbusCodec::TCP::decode(longFrame, D, REQUEST);
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_LEN, r, "should fail on too long frame");
    }

    // // ==== 4) UNIT ID ====
    // {
    //     // Test avec unit ID invalide pour une lecture
    //     Frame F = makeFrame(Case{REQUEST, READ_COILS, 0, 0, 1, false});
    //     std::vector<uint8_t> raw;
    //     uint16_t txnId = 0x1234;
    //     auto r = ModbusCodec::TCP::encode(F, raw, txnId);
    //     TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_SLAVEID, r, "should fail on invalid unit ID for read request");
    // }

    // ==== 5) UNIT ID 0 RESPONSES ====
    // Over TCP, Unit ID 0 addresses the server itself: its response echoes Unit ID 0
    {
        std::cout << "\n=== TEST UNIT ID 0 RESPONSES ===" << std::endl;
        
        for (uint8_t broadcastId : {0}) {
            std::cout << "\nTest avec broadcast ID: " << (int)broadcastId << std::endl;
            
            Frame F = makeFrame(Case{RESPONSE, READ_COILS, broadcastId, 0, 1, false});
            uint8_t _raw[256];
            ByteBuffer raw(_raw, sizeof(_raw));
            uint16_t txnId = 0x1234;
            
            std::cout << "Frame à encoder:" << std::endl;
            printFrame(F, "  ");
            
            auto r = ModbusCodec::TCP::encode(F, raw, txnId);
            if (r != ModbusCodec::SUCCESS) {
                std::cout << "Échec encode(): " << ModbusCodec::toString(r) << std::endl;
            }
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r, "should encode a response with Unit ID 0");
            TEST_ASSERT_EQUAL_HEX8_MESSAGE(0, raw[6], "Unit ID 0 should be echoed in the MBAP header");
        }
    }

    // ==== 6) EXCEPTIONS VARIÉES ====
    {
        std::cout << "\n=== TEST EXCEPTIONS VARIÉES ===" << std::endl;
        
        std::array<ExceptionCode, 3> exceptions = {
            ILLEGAL_DATA_ADDRESS,
            ILLEGAL_DATA_VALUE,
            SLAVE_DEVICE_FAILURE
        };
        
        for (auto ec : exceptions) {
            std::cout << "\nTest avec exception: " << toString(ec) << std::endl;
            
            Frame F = makeFrame(Case{RESPONSE, READ_HOLDING_REGISTERS, 1, 0, 1, true});
            F.exceptionCode = ec;
            uint8_t _raw[256];
            ByteBuffer raw(_raw, sizeof(_raw));
            uint16_t txnId = 0x1234;
            
            std::cout << "Frame à encoder:" << std::endl;
            printFrame(F, "  ");
            
            auto r = ModbusCodec::TCP::encode(F, raw, txnId);
            if (r != ModbusCodec::SUCCESS) {
                std::cout << "Échec encode(): " << ModbusCodec::toString(r) << std::endl;
            }
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r, "should encode exception response");
            
            std::cout << "Trame encodée (" << raw.size() << " octets):" << std::endl;
            std::cout << "MBAP: ";
            for (size_t i = 0; i < ModbusCodec::TCP::MBAP_SIZE; i++) {
                printf("%02X ", raw[i]);
            }
            std::cout << "\nPDU:  ";
            for (size_t i = ModbusCodec::TCP::MBAP_SIZE; i < raw.size(); i++) {
                printf("%02X ", raw[i]);
            }
            std::cout << std::endl;
            
            Frame D;
            r = ModbusCodec::TCP::decode(raw, D, RESPONSE);
            if (r != ModbusCodec::SUCCESS) {
                std::cout << "Échec decode(): " << ModbusCodec::toString(r) << std::endl;
            }
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r, "should decode exception response");
            
            if (D.exceptionCode != ec) {
                std::cout << "Exception code mismatch!" << std::endl;
                std::cout << "Expected: " << toString(ec) << std::endl;
                std::cout << "Got: " << toString(D.exceptionCode) << std::endl;
            }
            TEST_ASSERT_EQUAL_MESSAGE(ec, D.exceptionCode, "should preserve exception code");
            
            uint8_t fc = raw[ModbusCodec::TCP::MBAP_SIZE];
            std::cout << "Function code in PDU: 0x" << std::hex << (int)fc << std::dec << std::endl;
            TEST_ASSERT_TRUE_MESSAGE((fc & 0x80) != 0, "should set FC bit 7 for exception");
        }
    }

    // ==== 7) BORNES REGCOUNT ====
    {
        std::cout << "\n=== TEST BORNES REGCOUNT ===" << std::endl;
        
        struct TestCase {
            FunctionCode fc;
            uint16_t regCount;
            bool shouldSucceed;
            const char* desc;
        };
        
        std::vector<TestCase> tests = {
            {READ_COILS, 0, false, "regCount = 0 (invalide)"},
            {READ_COILS, MAX_COILS_READ, true, "regCount = MAX_COILS_READ"},
            {READ_COILS, uint16_t(MAX_COILS_READ + 1), false, "regCount > MAX_COILS_READ"},
            {READ_HOLDING_REGISTERS, MAX_REGISTERS_READ, true, "regCount = MAX_REGISTERS_READ"},
            {READ_HOLDING_REGISTERS, uint16_t(MAX_REGISTERS_READ + 1), false, "regCount > MAX_REGISTERS_READ"}
        };
        
        for (const auto& test : tests) {
            std::cout << "\nTest " << test.desc << std::endl;
            
            Frame F = makeFrame(Case{REQUEST, test.fc, 1, 0, test.regCount, false});
            uint8_t _raw[256];
            ByteBuffer raw(_raw, sizeof(_raw));
            uint16_t txnId = 0x1234;
            
            std::cout << "Frame à encoder:" << std::endl;
            printFrame(F, "  ");
            
            auto r = ModbusCodec::TCP::encode(F, raw, txnId);
            if (r != ModbusCodec::SUCCESS) {
                std::cout << "Échec encode(): " << ModbusCodec::toString(r) << std::endl;
            }
            if (test.shouldSucceed) {
                TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r, test.desc);
            } else {
                TEST_ASSERT_NOT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r, test.desc);
            }
        }
    }

    // ==== 8) MBAP ROUND-TRIP ====
    {
        // Test que le champ length est correctement calculé pour différents types de PDU
        struct TestCase {
            FunctionCode fc;
            uint16_t regCount;
            const char* desc;
        };
        
        std::vector<TestCase> mbapTests = {
            {READ_COILS, 1, "read single coil"},
            {READ_COILS, 10, "read multiple coils"},
            {READ_HOLDING_REGISTERS, 1, "read single register"},
            {READ_HOLDING_REGISTERS, 10, "read multiple registers"},
            {WRITE_MULTIPLE_REGISTERS, 5, "write multiple registers"}
        };

        for (const auto& test : mbapTests) {
            Frame F = makeFrame(Case{REQUEST, test.fc, 1, 0, test.regCount, false});
            uint8_t _raw[256];
            ByteBuffer raw(_raw, sizeof(_raw));
            uint16_t txnId = 0x1234;
            
            std::cout << "\n=== Test MBAP pour " << test.desc << " ===" << std::endl;
            std::cout << "Frame à encoder:" << std::endl;
            printFrame(F, "  ");
            
            auto r = ModbusCodec::TCP::encode(F, raw, txnId);
            if (r != ModbusCodec::SUCCESS) {
                std::cout << "Échec encode(): " << ModbusCodec::toString(r) << std::endl;
                continue;
            }
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r, test.desc);
            
            // Afficher la trame complète
            std::cout << "Trame encodée (" << raw.size() << " octets):" << std::endl;
            std::cout << "MBAP: ";
            for (size_t i = 0; i < ModbusCodec::TCP::MBAP_SIZE; i++) {
                printf("%02X ", raw[i]);
            }
            std::cout << "\nPDU:  ";
            for (size_t i = ModbusCodec::TCP::MBAP_SIZE; i < raw.size(); i++) {
                printf("%02X ", raw[i]);
            }
            std::cout << std::endl;
            
            // Vérifier le champ length du MBAP
            uint16_t mbapLength = (raw[4] << 8) | raw[5];
            size_t pduSize = raw.size() - ModbusCodec::TCP::MBAP_SIZE;
            std::cout << "MBAP length: " << mbapLength << std::endl;
            std::cout << "PDU size: " << pduSize << std::endl;
            std::cout << "Expected length: " << (pduSize + 1) << std::endl;
            std::cout << "Raw size: " << raw.size() << std::endl;
            std::cout << "MBAP_SIZE: " << ModbusCodec::TCP::MBAP_SIZE << std::endl;
            
            TEST_ASSERT_EQUAL_MESSAGE(pduSize + 1, mbapLength, 
                "MBAP length should be PDU size + 1 for unit ID");

            // Vérifier que decode() accepte cette longueur
            Frame D;
            std::cout << "\nDécodage de la trame..." << std::endl;
            r = ModbusCodec::TCP::decode(raw, D, REQUEST);
            if (r != ModbusCodec::SUCCESS) {
                std::cout << "Échec decode(): " << ModbusCodec::toString(r) << std::endl;
                std::cout << "Taille totale: " << raw.size() << " octets" << std::endl;
                std::cout << "Taille PDU attendue: " << (mbapLength - 1) << " octets" << std::endl;
                std::cout << "Taille PDU réelle: " << pduSize << " octets" << std::endl;
            }
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r, 
                "should accept correct MBAP length");
            
            // Vérifier que la frame décodée correspond
            if (!compareFrames(F, D)) {
                std::cout << "Frame originale:" << std::endl;
                printFrame(F, "  ");
                std::cout << "Frame décodée:" << std::endl;
                printFrame(D, "  ");
            }
            TEST_ASSERT_TRUE_MESSAGE(compareFrames(F, D), "round-trip frame comparison");
        }
    }

    // ==== 9) UNIT ID 0 EXCEPTIONS ====
    // Over TCP, the server answers Unit ID 0 with an exception too
    {
        std::cout << "\n=== TEST UNIT ID 0 EXCEPTIONS ===" << std::endl;
        
        for (uint8_t broadcastId : {0}) {
            std::cout << "\nTest avec broadcast ID: " << (int)broadcastId << std::endl;
            
            Frame F = makeFrame(Case{RESPONSE, READ_COILS, broadcastId, 0, 1, true});
            F.exceptionCode = ILLEGAL_DATA_ADDRESS;
            uint8_t _raw[256];
            ByteBuffer raw(_raw, sizeof(_raw));
            uint16_t txnId = 0x1234;
            
            std::cout << "Frame à encoder:" << std::endl;
            printFrame(F, "  ");
            
            auto r = ModbusCodec::TCP::encode(F, raw, txnId);
            if (r != ModbusCodec::SUCCESS) {
                std::cout << "Échec encode(): " << ModbusCodec::toString(r) << std::endl;
            }
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r, "should encode an exception with Unit ID 0");
            TEST_ASSERT_EQUAL_HEX8_MESSAGE(0, raw[6], "Unit ID 0 should be echoed in the MBAP header");
        }

        // Unit ID 255 n'est pas un broadcast en TCP : la réponse doit être encodée
        {
            std::cout << "\nTest réponse avec Unit ID 255" << std::endl;

            Frame F = makeFrame(Case{RESPONSE, READ_COILS, 255, 0, 1, true});
            F.exceptionCode = ILLEGAL_DATA_ADDRESS;
            uint8_t _raw[256];
            ByteBuffer raw(_raw, sizeof(_raw));

            auto r = ModbusCodec::TCP::encode(F, raw, 0x1234);
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r, "should encode a response with Unit ID 255");
            TEST_ASSERT_EQUAL_HEX8_MESSAGE(255, raw[6], "Unit ID 255 should be echoed in the MBAP header");
        }
    }

    // ==== 10) TRAMES TCP MALFORMÉES ====
    {
        std::cout << "\n=== TEST TRAMES TCP MALFORMÉES ===" << std::endl;
        
        // MBAP header incomplet
        {
            std::cout << "\nTest MBAP header incomplet" << std::endl;
            uint8_t _raw[ModbusCodec::TCP::MBAP_SIZE - 1];
            ByteBuffer raw(_raw, sizeof(_raw));
            std::cout << "Taille trame: " << raw.size() << " octets (MBAP_SIZE-1)" << std::endl;
            
            Frame D;
            auto r = ModbusCodec::TCP::decode(raw, D, REQUEST);
            if (r != ModbusCodec::SUCCESS) {
                std::cout << "Échec decode(): " << ModbusCodec::toString(r) << std::endl;
            }
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_LEN, r,
                "should reject incomplete MBAP header");
        }

        // PDU tronquée après le function code
        {
            std::cout << "\nTest PDU tronquée après FC" << std::endl;
            Frame F = makeFrame(Case{REQUEST, READ_COILS, 1, 0, 1, false});
            uint8_t _raw[256];
            ByteBuffer raw(_raw, sizeof(_raw));
            ModbusCodec::TCP::encode(F, raw, 0x1234);
            
            std::cout << "Trame originale (" << raw.size() << " octets):" << std::endl;
            for (auto b: raw) printf("%02X ", b);
            std::cout << std::endl;
            
            raw.resize(ModbusCodec::TCP::MBAP_SIZE + 1);
            // Corriger la longueur dans le MBAP header pour qu'elle corresponde à la nouvelle taille
            raw.write_at(4, 0x00);  // Length high byte
            raw.write_at(5, 0x02);  // Length low byte (unit ID + FC = 2 bytes)
            
            std::cout << "Trame tronquée (" << raw.size() << " octets):" << std::endl;
            for (auto b: raw) printf("%02X ", b);
            std::cout << std::endl;
            
            Frame D;
            auto r = ModbusCodec::TCP::decode(raw, D, REQUEST);
            if (r != ModbusCodec::SUCCESS) {
                std::cout << "Échec decode(): " << ModbusCodec::toString(r) << std::endl;
            }
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_LEN, r,
                "should reject truncated PDU");
        }

        // PDU tronquée au milieu des données
        {
            std::cout << "\nTest PDU tronquée au milieu des données" << std::endl;
            Frame F = makeFrame(Case{REQUEST, WRITE_MULTIPLE_REGISTERS, 1, 0, 5, false});
            uint8_t _raw[256];
            ByteBuffer raw(_raw, sizeof(_raw));
            ModbusCodec::TCP::encode(F, raw, 0x1234);
            
            std::cout << "Trame originale (" << raw.size() << " octets):" << std::endl;
            for (auto b: raw) printf("%02X ", b);
            std::cout << std::endl;
            
            raw.resize(raw.size() - 3);
            // Corriger la longueur dans le MBAP header pour qu'elle corresponde à la nouvelle taille
            uint16_t newLength = raw.size() - ModbusCodec::TCP::MBAP_SIZE + 1; // +1 pour unit ID
            raw.write_at(4, (newLength >> 8) & 0xFF);    // Length high byte
            raw.write_at(5, newLength & 0xFF);           // Length low byte
            
            std::cout << "Trame tronquée (" << raw.size() << " octets):" << std::endl;
            for (auto b: raw) printf("%02X ", b);
            std::cout << std::endl;
            
            Frame D;
            auto r = ModbusCodec::TCP::decode(raw, D, REQUEST);
            if (r != ModbusCodec::SUCCESS) {
                std::cout << "Échec decode(): " << ModbusCodec::toString(r) << std::endl;
            }
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_LEN, r,
                "should reject truncated data");
        }

        // Length MBAP incohérente
        {
            std::cout << "\nTest length MBAP incohérente" << std::endl;
            Frame F = makeFrame(Case{REQUEST, READ_COILS, 1, 0, 1, false});
            uint8_t _raw[256];
            ByteBuffer raw(_raw, sizeof(_raw));
            ModbusCodec::TCP::encode(F, raw, 0x1234);
            
            std::cout << "Trame originale (" << raw.size() << " octets):" << std::endl;
            for (auto b: raw) printf("%02X ", b);
            std::cout << std::endl;
            
            raw.write_at(4, 0xFF);
            raw.write_at(5, 0xFF);
            std::cout << "Trame corrompue (length = 0xFFFF):" << std::endl;
            for (auto b: raw) printf("%02X ", b);
            std::cout << std::endl;
            
            Frame D;
            auto r = ModbusCodec::TCP::decode(raw, D, REQUEST);
            if (r != ModbusCodec::SUCCESS) {
                std::cout << "Échec decode(): " << ModbusCodec::toString(r) << std::endl;
            }
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_MBAP_LEN, r,
                "should reject inconsistent MBAP length");
        }
    }

    // Itération sur tous les cas de test
    std::cout << "\n=== TESTS GÉNÉRIQUES ===" << std::endl;
    
    for (auto& C : cases) {
        Frame A = makeFrame(C);
        std::cout << "\nTest générique pour:" << std::endl;
        std::cout << "Type: " << toString(C.type) << std::endl;
        std::cout << "FC: " << toString(C.fc) << " (0x" << std::hex << (int)C.fc << ")" << std::dec << std::endl;
        std::cout << "UnitID: " << (int)C.slaveId << std::endl;
        std::cout << "RegAddr: " << C.regAddress << std::endl;
        std::cout << "RegCount: " << C.regCount << std::endl;
        std::cout << "IsException: " << (C.isException ? "true" : "false") << std::endl;
        
        uint8_t _raw[256];
        ByteBuffer raw(_raw, sizeof(_raw));
        uint16_t txnId = 0x1234;
        
        auto r = ModbusCodec::TCP::encode(A, raw, txnId);
        if (r != ModbusCodec::SUCCESS) {
            std::cout << "Échec encode(): " << ModbusCodec::toString(r) << std::endl;
        }
        
        if (C.type==REQUEST && !ModbusCodec::isValidSlaveId(C.slaveId,(uint8_t)C.fc,C.type,true))
            TEST_ASSERT_NOT_EQUAL_MESSAGE(ModbusCodec::SUCCESS,r,"should fail bad slaveId");
        else if (C.type==REQUEST && !ModbusCodec::isValidRegisterCount(C.regCount,(uint8_t)C.fc,C.type))
            TEST_ASSERT_NOT_EQUAL_MESSAGE(ModbusCodec::SUCCESS,r,"should fail bad regCount");
        else if (C.type==RESPONSE && (C.slaveId == 0 || C.slaveId == 255))
            TEST_ASSERT_NOT_EQUAL_MESSAGE(ModbusCodec::SUCCESS,r,"should fail broadcast response");
        else {
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS,r,"TCP encode");
            
            if (r == SUCCESS) {
                std::cout << "Trame encodée (" << raw.size() << " octets):" << std::endl;
                std::cout << "MBAP: ";
                for (size_t i = 0; i < ModbusCodec::TCP::MBAP_SIZE; i++) {
                    printf("%02X ", raw[i]);
                }
                std::cout << "\nPDU:  ";
                for (size_t i = ModbusCodec::TCP::MBAP_SIZE; i < raw.size(); i++) {
                    printf("%02X ", raw[i]);
                }
                std::cout << std::endl;
            }
            
            Frame B;
            auto rd = ModbusCodec::TCP::decode(raw,B,C.type);
            if (rd != ModbusCodec::SUCCESS) {
                std::cout << "Échec decode(): " << ModbusCodec::toString(rd) << std::endl;
            }
            
            // exception vs normal
            if (C.isException) {
                TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, rd,"exception responses decode OK");
                TEST_ASSERT_EQUAL_MESSAGE(A.exceptionCode,B.exceptionCode,"exceptionCode");
            } else {
                TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, rd,"TCP decode");
                if (rd == SUCCESS && !C.isException && !compareFrames(A,B)) {
                    std::cout << "Échec round-trip!" << std::endl;
                    std::cout << "Frame originale:" << std::endl;
                    printFrame(A, "  ");
                    std::cout << "Frame décodée:" << std::endl;
                    printFrame(B, "  ");
                }
                TEST_ASSERT_TRUE_MESSAGE(compareFrames(A,B),"round-trip TCP");
            }
        }
    }
    
    std::cout << "\n=== FIN DES TESTS TCP ===\n" << std::endl;
}

// ===================================================================================
// DATA TYPE CONVERSION TESTS
// ===================================================================================

void test_conversion_float_operations() {
    using namespace Modbus;
    
    Frame frame;
    float testValue = 123.456f;
    float result = 0.0f;
    
    // Test ABCD (Big Endian)
    frame.clearData();
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setFloat(testValue, 0, ByteOrder::ABCD), "setFloat ABCD should return 2");
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.regCount, "regCount should be auto-incremented to 2");
    TEST_ASSERT_TRUE_MESSAGE(frame.getFloat(result, 0, ByteOrder::ABCD), "getFloat ABCD should succeed");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.001f, testValue, result, "Float round-trip ABCD");
    
    // Test CDAB (Word Swap - very common in Modbus)
    frame.clearData();
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setFloat(testValue, 0, ByteOrder::CDAB), "setFloat CDAB should return 2");
    TEST_ASSERT_TRUE_MESSAGE(frame.getFloat(result, 0, ByteOrder::CDAB), "getFloat CDAB should succeed");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.001f, testValue, result, "Float round-trip CDAB");
    
    // Test BADC (Byte + Word Swap)
    frame.clearData();
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setFloat(testValue, 0, ByteOrder::BADC), "setFloat BADC should return 2");
    TEST_ASSERT_TRUE_MESSAGE(frame.getFloat(result, 0, ByteOrder::BADC), "getFloat BADC should succeed");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.001f, testValue, result, "Float round-trip BADC");
    
    // Test DCBA (Little Endian)
    frame.clearData();
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setFloat(testValue, 0, ByteOrder::DCBA), "setFloat DCBA should return 2");
    TEST_ASSERT_TRUE_MESSAGE(frame.getFloat(result, 0, ByteOrder::DCBA), "getFloat DCBA should succeed");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.001f, testValue, result, "Float round-trip DCBA");
}

void test_conversion_uint32_operations() {
    using namespace Modbus;
    
    Frame frame;
    uint32_t testValue = 0x12345678;
    uint32_t result = 0;
    
    // Test ABCD
    frame.clearData();
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setUint32(testValue, 0, ByteOrder::ABCD), "setUint32 ABCD should return 2");
    TEST_ASSERT_TRUE_MESSAGE(frame.getUint32(result, 0, ByteOrder::ABCD), "getUint32 ABCD should succeed");
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(testValue, result, "Uint32 round-trip ABCD");
    
    // Test CDAB - verify raw data is swapped correctly
    frame.clearData();
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setUint32(testValue, 0, ByteOrder::CDAB), "setUint32 CDAB should return 2");
    TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x5678, frame.data[0], "CDAB word1 should be low word");
    TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x1234, frame.data[1], "CDAB word2 should be high word");
    TEST_ASSERT_TRUE_MESSAGE(frame.getUint32(result, 0, ByteOrder::CDAB), "getUint32 CDAB should succeed");
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(testValue, result, "Uint32 round-trip CDAB");
    
    // Test BADC
    frame.clearData();
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setUint32(testValue, 0, ByteOrder::BADC), "setUint32 BADC should return 2");
    TEST_ASSERT_TRUE_MESSAGE(frame.getUint32(result, 0, ByteOrder::BADC), "getUint32 BADC should succeed");
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(testValue, result, "Uint32 round-trip BADC");
    
    // Test DCBA
    frame.clearData();
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setUint32(testValue, 0, ByteOrder::DCBA), "setUint32 DCBA should return 2");
    TEST_ASSERT_TRUE_MESSAGE(frame.getUint32(result, 0, ByteOrder::DCBA), "getUint32 DCBA should succeed");
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(testValue, result, "Uint32 round-trip DCBA");
}

void test_conversion_int32_operations() {
    using namespace Modbus;
    
    Frame frame;
    int32_t testValue = -123456789;
    int32_t result = 0;
    
    // Test all byte orders
    ByteOrder orders[] = {ByteOrder::ABCD, ByteOrder::CDAB, ByteOrder::BADC, ByteOrder::DCBA};
    
    for (size_t i = 0; i < 4; ++i) {
        frame.clearData();
        TEST_ASSERT_EQUAL_MESSAGE(2, frame.setInt32(testValue, 0, orders[i]), "setInt32 should return 2");
        TEST_ASSERT_TRUE_MESSAGE(frame.getInt32(result, 0, orders[i]), "getInt32 should succeed");
        TEST_ASSERT_EQUAL_INT32_MESSAGE(testValue, result, "Int32 round-trip");
    }
}

void test_conversion_uint16_operations() {
    using namespace Modbus;
    
    Frame frame;
    uint16_t testValue = 0xABCD;
    uint16_t result = 0;
    
    // Test AB (Big Endian)
    frame.clearData();
    TEST_ASSERT_EQUAL_MESSAGE(1, frame.setUint16(testValue, 0, ByteOrder::AB), "setUint16 AB should return 1");
    TEST_ASSERT_EQUAL_MESSAGE(1, frame.regCount, "regCount should be auto-incremented to 1");
    TEST_ASSERT_EQUAL_HEX16_MESSAGE(0xABCD, frame.data[0], "AB should preserve byte order");
    TEST_ASSERT_TRUE_MESSAGE(frame.getUint16(result, 0, ByteOrder::AB), "getUint16 AB should succeed");
    TEST_ASSERT_EQUAL_HEX16_MESSAGE(testValue, result, "Uint16 round-trip AB");
    
    // Test BA (Little Endian)
    frame.clearData();
    TEST_ASSERT_EQUAL_MESSAGE(1, frame.setUint16(testValue, 0, ByteOrder::BA), "setUint16 BA should return 1");
    TEST_ASSERT_EQUAL_HEX16_MESSAGE(0xCDAB, frame.data[0], "BA should swap bytes");
    TEST_ASSERT_TRUE_MESSAGE(frame.getUint16(result, 0, ByteOrder::BA), "getUint16 BA should succeed");
    TEST_ASSERT_EQUAL_HEX16_MESSAGE(testValue, result, "Uint16 round-trip BA");
}

void test_conversion_int16_operations() {
    using namespace Modbus;
    
    Frame frame;
    int16_t testValue = -12345;
    int16_t result = 0;
    
    // Test AB
    frame.clearData();
    TEST_ASSERT_EQUAL_MESSAGE(1, frame.setInt16(testValue, 0, ByteOrder::AB), "setInt16 AB should return 1");
    TEST_ASSERT_TRUE_MESSAGE(frame.getInt16(result, 0, ByteOrder::AB), "getInt16 AB should succeed");
    TEST_ASSERT_EQUAL_INT16_MESSAGE(testValue, result, "Int16 round-trip AB");
    
    // Test BA
    frame.clearData();
    TEST_ASSERT_EQUAL_MESSAGE(1, frame.setInt16(testValue, 0, ByteOrder::BA), "setInt16 BA should return 1");
    TEST_ASSERT_TRUE_MESSAGE(frame.getInt16(result, 0, ByteOrder::BA), "getInt16 BA should succeed");
    TEST_ASSERT_EQUAL_INT16_MESSAGE(testValue, result, "Int16 round-trip BA");
}

void test_conversion_regcount_auto_increment() {
    using namespace Modbus;
    
    Frame frame;
    frame.clearData();
    
    // Initially regCount should be 0
    TEST_ASSERT_EQUAL_MESSAGE(0, frame.regCount, "Initial regCount should be 0");
    
    // Set float at index 2 - should update regCount to 4
    TEST_ASSERT_NOT_EQUAL(0, frame.setFloat(123.45f, 2, ByteOrder::ABCD));
    TEST_ASSERT_EQUAL_MESSAGE(4, frame.regCount, "regCount should be 4 after setFloat at index 2");
    
    // Set uint16 at index 5 - should update regCount to 6
    TEST_ASSERT_NOT_EQUAL(0, frame.setUint16(0x1234, 5, ByteOrder::AB));
    TEST_ASSERT_EQUAL_MESSAGE(6, frame.regCount, "regCount should be 6 after setUint16 at index 5");
    
    // Set uint32 at index 0 - should not change regCount (still 6)
    TEST_ASSERT_NOT_EQUAL(0, frame.setUint32(0x12345678, 0, ByteOrder::ABCD));
    TEST_ASSERT_EQUAL_MESSAGE(6, frame.regCount, "regCount should remain 6 when setting at lower index");
}

void test_conversion_boundary_conditions() {
    using namespace Modbus;
    
    Frame frame;
    
    // Test writing at the edge of the buffer
    frame.clearData();
    
    // Should succeed - last 2 registers
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setUint32(0x12345678, FRAME_DATASIZE - 2), "Should succeed at buffer edge");
    
    // Should fail - would exceed buffer
    TEST_ASSERT_EQUAL_MESSAGE(0, frame.setUint32(0x12345678, FRAME_DATASIZE - 1), "Should fail when exceeding buffer");
    
    // Should fail - would exceed buffer
    TEST_ASSERT_EQUAL_MESSAGE(0, frame.setFloat(123.45f, FRAME_DATASIZE), "Should fail when at buffer limit");
    
    // Test reading beyond regCount
    frame.clearData();
    TEST_ASSERT_NOT_EQUAL(0, frame.setUint32(0x12345678, 0));  // Sets regCount to 2
    
    uint32_t result;
    // Should fail - trying to read beyond regCount
    TEST_ASSERT_FALSE_MESSAGE(frame.getUint32(result, 2), "Should fail when reading beyond regCount");
}

void test_conversion_mixed_data_types() {
    using namespace Modbus;
    
    Frame frame;
    frame.clearData();
    
    // Build a frame with mixed data types
    float floatVal = 98.765f;
    uint32_t uint32Val = 0xDEADBEEF;
    int16_t int16Val = -999;
    
    // Set values at different positions (no order constraint!)
    size_t totalRegs = 0;
    totalRegs += frame.setFloat(floatVal, 0, ByteOrder::CDAB);      // Registers 0-1
    totalRegs += frame.setUint32(uint32Val, 2, ByteOrder::CDAB);    // Registers 2-3
    totalRegs += frame.setInt16(int16Val, 4, ByteOrder::AB);        // Register 4
    
    TEST_ASSERT_EQUAL_MESSAGE(5, totalRegs, "Total registers set should be 5");
    TEST_ASSERT_EQUAL_MESSAGE(5, frame.regCount, "regCount should be 5");
    
    // Read values back
    float readFloat;
    uint32_t readUint32;
    int16_t readInt16;
    
    TEST_ASSERT_TRUE_MESSAGE(frame.getFloat(readFloat, 0, ByteOrder::CDAB), "getFloat should succeed");
    TEST_ASSERT_TRUE_MESSAGE(frame.getUint32(readUint32, 2, ByteOrder::CDAB), "getUint32 should succeed");
    TEST_ASSERT_TRUE_MESSAGE(frame.getInt16(readInt16, 4, ByteOrder::AB), "getInt16 should succeed");
    
    // Verify values
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.001f, floatVal, readFloat, "Float value should match");
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(uint32Val, readUint32, "Uint32 value should match");
    TEST_ASSERT_EQUAL_INT16_MESSAGE(int16Val, readInt16, "Int16 value should match");
}

void test_conversion_overwrite_scenarios() {
    using namespace Modbus;
    
    Frame frame;
    frame.clearData();
    
    // Test that we can overwrite values (no anti-overwrite protection)
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setUint32(0x11111111, 0, ByteOrder::ABCD), "First setUint32 should succeed");
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setUint32(0x22222222, 0, ByteOrder::ABCD), "Second setUint32 should succeed (overwrite)");
    
    uint32_t result;
    TEST_ASSERT_TRUE_MESSAGE(frame.getUint32(result, 0, ByteOrder::ABCD), "getUint32 should succeed");
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(0x22222222, result, "Should get overwritten value");
    
    // Test partial overlap
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setUint32(0x33333333, 1, ByteOrder::ABCD), "Partial overlap should succeed");
    
    // Test that we can set values in any order
    frame.clearData();
    TEST_ASSERT_EQUAL_MESSAGE(1, frame.setUint16(0x1234, 5, ByteOrder::AB), "Set at index 5 first");
    TEST_ASSERT_EQUAL_MESSAGE(6, frame.regCount, "regCount should be 6");
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setFloat(123.45f, 2, ByteOrder::ABCD), "Set at index 2 second");
    TEST_ASSERT_EQUAL_MESSAGE(6, frame.regCount, "regCount should remain 6");
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setUint32(0xABCDEF01, 0, ByteOrder::CDAB), "Set at index 0 last");
    TEST_ASSERT_EQUAL_MESSAGE(6, frame.regCount, "regCount should remain 6");
}

void test_conversion_extreme_values() {
    using namespace Modbus;
    
    Frame frame;
    frame.clearData();
    
    // Float extremes
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setFloat(FLT_MAX, 0), "Should handle FLT_MAX");
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setFloat(FLT_MIN, 2), "Should handle FLT_MIN");
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setFloat(-FLT_MAX, 4), "Should handle -FLT_MAX");
    
    // NaN and infinity
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setFloat(NAN, 6), "Should handle NaN");
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setFloat(INFINITY, 8), "Should handle INFINITY");
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setFloat(-INFINITY, 10), "Should handle -INFINITY");
    
    // Integer extremes
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setUint32(UINT32_MAX, 12), "Should handle UINT32_MAX");
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setInt32(INT32_MIN, 14), "Should handle INT32_MIN");
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setInt32(INT32_MAX, 16), "Should handle INT32_MAX");
    TEST_ASSERT_EQUAL_MESSAGE(1, frame.setUint16(UINT16_MAX, 18), "Should handle UINT16_MAX");
    TEST_ASSERT_EQUAL_MESSAGE(1, frame.setInt16(INT16_MIN, 19), "Should handle INT16_MIN");
    TEST_ASSERT_EQUAL_MESSAGE(1, frame.setInt16(INT16_MAX, 20), "Should handle INT16_MAX");
    
    // Verify we can read back the values
    float floatResult;
    uint32_t uint32Result;
    int32_t int32Result;
    uint16_t uint16Result;
    int16_t int16Result;
    
    TEST_ASSERT_TRUE_MESSAGE(frame.getFloat(floatResult, 0), "Should read FLT_MAX");
    TEST_ASSERT_EQUAL_FLOAT_MESSAGE(FLT_MAX, floatResult, "FLT_MAX should match");
    
    TEST_ASSERT_TRUE_MESSAGE(frame.getUint32(uint32Result, 12), "Should read UINT32_MAX");
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(UINT32_MAX, uint32Result, "UINT32_MAX should match");
    
    TEST_ASSERT_TRUE_MESSAGE(frame.getInt16(int16Result, 20), "Should read INT16_MAX");
    TEST_ASSERT_EQUAL_MESSAGE(INT16_MAX, int16Result, "INT16_MAX should match");
}

void test_conversion_invalid_parameters() {
    using namespace Modbus;
    
    Frame frame;
    frame.clearData();
    
    // Invalid ByteOrder values (cast from invalid integers)
    TEST_ASSERT_EQUAL_MESSAGE(0, frame.setFloat(123.45f, 0, static_cast<ByteOrder>(99)), "Should reject invalid ByteOrder");
    TEST_ASSERT_EQUAL_MESSAGE(0, frame.setUint32(12345, 0, static_cast<ByteOrder>(-1)), "Should reject negative ByteOrder");
    TEST_ASSERT_EQUAL_MESSAGE(0, frame.setUint16(100, 0, static_cast<ByteOrder>(50)), "Should reject invalid 16-bit ByteOrder");
    
    // Invalid reading with bad ByteOrder
    float floatResult;
    uint32_t uint32Result;
    uint16_t uint16Result;
    
    TEST_ASSERT_FALSE_MESSAGE(frame.getFloat(floatResult, 0, static_cast<ByteOrder>(99)), "Should reject invalid ByteOrder for getFloat");
    TEST_ASSERT_FALSE_MESSAGE(frame.getUint32(uint32Result, 0, static_cast<ByteOrder>(-1)), "Should reject invalid ByteOrder for getUint32");
    TEST_ASSERT_FALSE_MESSAGE(frame.getUint16(uint16Result, 0, static_cast<ByteOrder>(50)), "Should reject invalid ByteOrder for getUint16");
}

void test_conversion_endianness_consistency() {
    using namespace Modbus;
    
    // Test that set + get with same ByteOrder is consistent
    Frame frame;
    
    // Test all valid ByteOrder values for 32-bit types
    ByteOrder orders32[] = {ByteOrder::ABCD, ByteOrder::CDAB, ByteOrder::BADC, ByteOrder::DCBA};
    for (auto order : orders32) {
        frame.clearData();
        
        // Float consistency
        float originalFloat = 123.456789f;
        if (frame.setFloat(originalFloat, 0, order) == 2) {
            float readFloat;
            TEST_ASSERT_TRUE_MESSAGE(frame.getFloat(readFloat, 0, order), "Should read back float with same endianness");
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.001f, originalFloat, readFloat, "Float roundtrip should be accurate");
        }
        
        // uint32_t consistency
        uint32_t originalUint32 = 0x12345678;
        if (frame.setUint32(originalUint32, 2, order) == 2) {
            uint32_t readUint32;
            TEST_ASSERT_TRUE_MESSAGE(frame.getUint32(readUint32, 2, order), "Should read back uint32 with same endianness");
            TEST_ASSERT_EQUAL_HEX32_MESSAGE(originalUint32, readUint32, "uint32 roundtrip should be exact");
        }
        
        // int32_t consistency
        int32_t originalInt32 = -0x12345678;
        if (frame.setInt32(originalInt32, 4, order) == 2) {
            int32_t readInt32;
            TEST_ASSERT_TRUE_MESSAGE(frame.getInt32(readInt32, 4, order), "Should read back int32 with same endianness");
            TEST_ASSERT_EQUAL_MESSAGE(originalInt32, readInt32, "int32 roundtrip should be exact");
        }
    }
    
    // Test 16-bit types
    ByteOrder orders16[] = {ByteOrder::AB, ByteOrder::BA};
    for (auto order : orders16) {
        frame.clearData();
        
        uint16_t originalUint16 = 0x1234;
        if (frame.setUint16(originalUint16, 0, order) == 1) {
            uint16_t readUint16;
            TEST_ASSERT_TRUE_MESSAGE(frame.getUint16(readUint16, 0, order), "Should read back uint16 with same endianness");
            TEST_ASSERT_EQUAL_HEX16_MESSAGE(originalUint16, readUint16, "uint16 roundtrip should be exact");
        }
        
        int16_t originalInt16 = -0x1234;
        if (frame.setInt16(originalInt16, 1, order) == 1) {
            int16_t readInt16;
            TEST_ASSERT_TRUE_MESSAGE(frame.getInt16(readInt16, 1, order), "Should read back int16 with same endianness");
            TEST_ASSERT_EQUAL_MESSAGE(originalInt16, readInt16, "int16 roundtrip should be exact");
        }
    }
}

void test_conversion_capacity_limits() {
    using namespace Modbus;
    
    Frame frame;
    frame.clearData();
    
    const size_t maxRegs = 125; // FRAME_DATASIZE
    
    // Test at exact limit
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setFloat(1.0f, maxRegs-2), "Should set float at position 123-124");
    TEST_ASSERT_EQUAL_MESSAGE(0, frame.setFloat(2.0f, maxRegs-1), "Should reject float at position 124-125 (overflows)");
    TEST_ASSERT_EQUAL_MESSAGE(0, frame.setUint32(123, maxRegs), "Should reject uint32 at position 125+ (out of bounds)");
    TEST_ASSERT_EQUAL_MESSAGE(0, frame.setUint32(456, maxRegs+10), "Should reject uint32 way out of bounds");
    
    // Test 16-bit types at limit
    TEST_ASSERT_EQUAL_MESSAGE(1, frame.setUint16(100, maxRegs-1), "Should set uint16 at last position");
    TEST_ASSERT_EQUAL_MESSAGE(0, frame.setUint16(200, maxRegs), "Should reject uint16 past end");
    
    // Verify reading at limits
    float floatResult;
    uint16_t uint16Result;
    TEST_ASSERT_TRUE_MESSAGE(frame.getFloat(floatResult, maxRegs-2), "Should read float at limit");
    TEST_ASSERT_TRUE_MESSAGE(frame.getUint16(uint16Result, maxRegs-1), "Should read uint16 at limit");
    TEST_ASSERT_FALSE_MESSAGE(frame.getFloat(floatResult, maxRegs-1), "Should reject reading float past limit");
    TEST_ASSERT_FALSE_MESSAGE(frame.getUint16(uint16Result, maxRegs), "Should reject reading uint16 past limit");
}

void test_conversion_insufficient_data() {
    using namespace Modbus;
    
    Frame frame;
    frame.clearData();
    frame.regCount = 3; // Only 3 registers of data
    
    float floatResult;
    uint32_t uint32Result;
    uint16_t uint16Result;
    
    // Attempts to read beyond available data
    TEST_ASSERT_FALSE_MESSAGE(frame.getFloat(floatResult, 2), "Should reject float at reg 2-3 with regCount=3");
    TEST_ASSERT_FALSE_MESSAGE(frame.getUint32(uint32Result, 2), "Should reject uint32 at reg 2-3 with regCount=3");
    TEST_ASSERT_TRUE_MESSAGE(frame.getUint16(uint16Result, 2), "Should accept uint16 at reg 2 with regCount=3");
    TEST_ASSERT_FALSE_MESSAGE(frame.getUint16(uint16Result, 3), "Should reject uint16 at reg 3 with regCount=3");
    
    // Test with regCount = 0
    frame.regCount = 0;
    TEST_ASSERT_FALSE_MESSAGE(frame.getFloat(floatResult, 0), "Should reject any read with regCount=0");
    TEST_ASSERT_FALSE_MESSAGE(frame.getUint16(uint16Result, 0), "Should reject any read with regCount=0");
}

void test_conversion_mixed_with_raw_api() {
    using namespace Modbus;
    
    Frame frame;
    frame.clearData();
    
    // Set raw registers first
    std::vector<uint16_t> rawData = {0x1234, 0x5678, 0xABCD, 0xEF01};
    TEST_ASSERT_TRUE(frame.setRegisters(rawData));
    
    // Read with conversion API
    uint32_t value;
    TEST_ASSERT_TRUE_MESSAGE(frame.getUint32(value, 0, ByteOrder::ABCD), "Should read raw data with conversion API");
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(0x12345678, value, "Should get correct ABCD conversion");
    
    TEST_ASSERT_TRUE_MESSAGE(frame.getUint32(value, 0, ByteOrder::CDAB), "Should read raw data with word swap");
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(0x56781234, value, "Should get correct CDAB conversion");
    
    // Overwrite with conversion API
    TEST_ASSERT_EQUAL_MESSAGE(2, frame.setFloat(999.0f, 2, ByteOrder::CDAB), "Should overwrite with conversion API");
    
    // Verify that first two registers are intact
    TEST_ASSERT_TRUE_MESSAGE(frame.getUint32(value, 0, ByteOrder::ABCD), "Should still read first registers");
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(0x12345678, value, "First registers should be unchanged");
    
    // Verify mixed access works
    uint16_t rawReg = frame.getRegister(0);
    TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x1234, rawReg, "Raw register access should work after conversion operations");
    
    float floatResult;
    TEST_ASSERT_TRUE_MESSAGE(frame.getFloat(floatResult, 2, ByteOrder::CDAB), "Should read back converted float");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.1f, 999.0f, floatResult, "Float should be accurate");
}

// ===================================================================================
// COIL RESPONSE BYTECOUNT BOUNDS TESTS
// ===================================================================================

/* @brief A READ_COILS / READ_DISCRETE_INPUTS response with an oversized byteCount
 * (valid CRC / valid MBAP length) must be rejected, NOT decoded — otherwise
 * extractCoils() writes past the 125-word Frame::data array (out-of-bounds write).
 */
void test_codec_read_coils_bytecount_overflow() {
    using namespace Modbus;
    using namespace ModbusCodec;

    // Largest byteCount the data buffer can hold: FRAME_DATASIZE words * 16 bits / 8 = 250 bytes (2000 coils)
    constexpr uint8_t MAX_COIL_BYTES = (uint8_t)((FRAME_DATASIZE * 16) / 8);

    // ---- RTU: forged READ_COILS response, byteCount = 251 (overflow), valid CRC ----
    {
        uint8_t _raw[256];
        ByteBuffer raw(_raw, sizeof(_raw));
        raw.push_back(0x01);                       // slaveId
        raw.push_back((uint8_t)READ_COILS);        // fc = 0x01
        raw.push_back(MAX_COIL_BYTES + 1);         // malicious byteCount = 251
        for (int i = 0; i < MAX_COIL_BYTES + 1; ++i) raw.push_back(0xFF);
        ModbusCodec::RTU::appendCRC(raw);          // valid CRC over the forged frame
        TEST_ASSERT_EQUAL_MESSAGE(256, raw.size(), "forged RTU frame should be exactly 256 bytes");

        Frame D;
        auto r = ModbusCodec::RTU::decode(raw, D, RESPONSE);
        TEST_ASSERT_NOT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r,
            "RTU: oversized READ_COILS byteCount must be rejected (no OOB write)");
    }

    // ---- RTU: same path for READ_DISCRETE_INPUTS ----
    {
        uint8_t _raw[256];
        ByteBuffer raw(_raw, sizeof(_raw));
        raw.push_back(0x01);
        raw.push_back((uint8_t)READ_DISCRETE_INPUTS); // fc = 0x02
        raw.push_back(MAX_COIL_BYTES + 1);
        for (int i = 0; i < MAX_COIL_BYTES + 1; ++i) raw.push_back(0xFF);
        ModbusCodec::RTU::appendCRC(raw);

        Frame D;
        auto r = ModbusCodec::RTU::decode(raw, D, RESPONSE);
        TEST_ASSERT_NOT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r,
            "RTU: oversized READ_DISCRETE_INPUTS byteCount must be rejected (no OOB write)");
    }

    // ---- TCP: forged READ_COILS response, byteCount = 251, consistent MBAP length ----
    {
        uint8_t _raw[260];
        ByteBuffer raw(_raw, sizeof(_raw));
        // MBAP
        raw.push_back(0x12); raw.push_back(0x34);  // transaction ID
        raw.push_back(0x00); raw.push_back(0x00);  // protocol ID
        // length = unitId(1) + fc(1) + byteCount(1) + data(251) = 254
        uint16_t mbapLen = (uint16_t)(1 + 1 + 1 + (MAX_COIL_BYTES + 1));
        raw.push_back((mbapLen >> 8) & 0xFF); raw.push_back(mbapLen & 0xFF);
        raw.push_back(0x01);                       // unit ID
        // PDU
        raw.push_back((uint8_t)READ_COILS);
        raw.push_back(MAX_COIL_BYTES + 1);
        for (int i = 0; i < MAX_COIL_BYTES + 1; ++i) raw.push_back(0xFF);
        TEST_ASSERT_EQUAL_MESSAGE(260, raw.size(), "forged TCP frame should be exactly 260 bytes");

        Frame D;
        auto r = ModbusCodec::TCP::decode(raw, D, RESPONSE);
        TEST_ASSERT_NOT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r,
            "TCP: oversized READ_COILS byteCount must be rejected (no OOB write)");
    }

    // ---- Regression: the maximum legal byteCount (2000 coils -> 250 bytes) still decodes ----
    {
        uint8_t _raw[256];
        ByteBuffer raw(_raw, sizeof(_raw));
        raw.push_back(0x01);
        raw.push_back((uint8_t)READ_COILS);
        raw.push_back(MAX_COIL_BYTES);             // 250 bytes = 2000 coils (legal max)
        for (int i = 0; i < MAX_COIL_BYTES; ++i) raw.push_back(0xAA);
        ModbusCodec::RTU::appendCRC(raw);

        Frame D;
        auto r = ModbusCodec::RTU::decode(raw, D, RESPONSE);
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, r,
            "RTU: maximum legal READ_COILS byteCount (250) must still decode");
        TEST_ASSERT_EQUAL_MESSAGE(MAX_COIL_BYTES * 8, D.regCount,
            "decoded coil count should be 2000");
    }
}

// ===================================================================================
// WRITE_MULTIPLE REQUEST REGCOUNT VALIDATION TESTS
// ===================================================================================

/* @brief A WRITE_MULTIPLE_COILS / WRITE_MULTIPLE_REGISTERS request must have its
 * regCount validated against the protocol limits at decode time (like READ requests),
 * even when its byteCount field is internally consistent. regCount = 0 or regCount
 * above the spec maximum must be rejected.
 */
void test_codec_write_multiple_regcount_validation() {
    using namespace Modbus;
    using namespace ModbusCodec;

    // ---- RTU: WRITE_MULTIPLE_COILS request with regCount = 0 (illegal) ----
    {
        uint8_t _raw[256];
        ByteBuffer raw(_raw, sizeof(_raw));
        raw.push_back(0x01);                            // slaveId
        raw.push_back((uint8_t)WRITE_MULTIPLE_COILS);   // 0x0F
        raw.push_back(0x00); raw.push_back(0x10);       // regAddress
        raw.push_back(0x00); raw.push_back(0x00);       // regCount = 0
        raw.push_back(0x00);                            // byteCount = 0 (consistent with regCount)
        ModbusCodec::RTU::appendCRC(raw);

        Frame D;
        auto r = ModbusCodec::RTU::decode(raw, D, REQUEST);
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_REG_COUNT, r,
            "RTU: WRITE_MULTIPLE_COILS request with regCount=0 must be rejected");
    }

    // ---- RTU: WRITE_MULTIPLE_COILS request with regCount > MAX_COILS_WRITE ----
    {
        const uint16_t badCount = (uint16_t)(MAX_COILS_WRITE + 1); // 1969
        const uint8_t byteCount = (uint8_t)((badCount + 7) / 8);   // 247 (internally consistent)
        uint8_t _raw[256];
        ByteBuffer raw(_raw, sizeof(_raw));
        raw.push_back(0x01);
        raw.push_back((uint8_t)WRITE_MULTIPLE_COILS);
        raw.push_back(0x00); raw.push_back(0x00);                  // regAddress
        raw.push_back((badCount >> 8) & 0xFF); raw.push_back(badCount & 0xFF);
        raw.push_back(byteCount);
        for (int i = 0; i < byteCount; ++i) raw.push_back(0xFF);
        ModbusCodec::RTU::appendCRC(raw);

        Frame D;
        auto r = ModbusCodec::RTU::decode(raw, D, REQUEST);
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_REG_COUNT, r,
            "RTU: WRITE_MULTIPLE_COILS request with regCount > MAX_COILS_WRITE must be rejected");
    }

    // ---- RTU: WRITE_MULTIPLE_REGISTERS request with regCount = 0 (illegal) ----
    {
        uint8_t _raw[256];
        ByteBuffer raw(_raw, sizeof(_raw));
        raw.push_back(0x01);
        raw.push_back((uint8_t)WRITE_MULTIPLE_REGISTERS); // 0x10
        raw.push_back(0x00); raw.push_back(0x00);         // regAddress
        raw.push_back(0x00); raw.push_back(0x00);         // regCount = 0
        raw.push_back(0x00);                              // byteCount = 0
        ModbusCodec::RTU::appendCRC(raw);

        Frame D;
        auto r = ModbusCodec::RTU::decode(raw, D, REQUEST);
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_REG_COUNT, r,
            "RTU: WRITE_MULTIPLE_REGISTERS request with regCount=0 must be rejected");
    }

    // ---- TCP: WRITE_MULTIPLE_REGISTERS request with regCount = 0 (illegal) ----
    {
        uint8_t _raw[64];
        ByteBuffer raw(_raw, sizeof(_raw));
        raw.push_back(0x00); raw.push_back(0x01);   // transaction ID
        raw.push_back(0x00); raw.push_back(0x00);   // protocol ID
        raw.push_back(0x00); raw.push_back(0x07);   // length = unitId + fc + addr + count + byteCount = 7
        raw.push_back(0x01);                        // unit ID
        raw.push_back((uint8_t)WRITE_MULTIPLE_REGISTERS);
        raw.push_back(0x00); raw.push_back(0x00);   // regAddress
        raw.push_back(0x00); raw.push_back(0x00);   // regCount = 0
        raw.push_back(0x00);                        // byteCount = 0

        Frame D;
        auto r = ModbusCodec::TCP::decode(raw, D, REQUEST);
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_REG_COUNT, r,
            "TCP: WRITE_MULTIPLE_REGISTERS request with regCount=0 must be rejected");
    }

    // ---- Regression: valid WRITE_MULTIPLE requests still round-trip ----
    {
        Frame F = makeFrame(Case{REQUEST, WRITE_MULTIPLE_COILS, 1, 0, 10, false});
        uint8_t _raw[256];
        ByteBuffer raw(_raw, sizeof(_raw));
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, ModbusCodec::RTU::encode(F, raw),
            "encode valid WRITE_MULTIPLE_COILS");
        Frame D;
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, ModbusCodec::RTU::decode(raw, D, REQUEST),
            "decode valid WRITE_MULTIPLE_COILS");
        TEST_ASSERT_TRUE_MESSAGE(compareFrames(F, D), "round-trip valid WRITE_MULTIPLE_COILS");

        F = makeFrame(Case{REQUEST, WRITE_MULTIPLE_REGISTERS, 1, 0, 5, false});
        raw.clear();
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, ModbusCodec::RTU::encode(F, raw),
            "encode valid WRITE_MULTIPLE_REGISTERS");
        Frame D2;
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, ModbusCodec::RTU::decode(raw, D2, REQUEST),
            "decode valid WRITE_MULTIPLE_REGISTERS");
        TEST_ASSERT_TRUE_MESSAGE(compareFrames(F, D2), "round-trip valid WRITE_MULTIPLE_REGISTERS");
    }
}

// ===================================================================================
// EXCEPTION PDU EDGE CASES
// ===================================================================================

/* @brief Bit 7 of the function code only exists in exception responses: a request PDU
 * `83 00` must be rejected as an invalid function code (it was decoded as an FC03 request).
 * An exception response may answer a function code we don't support (ILLEGAL_FUNCTION):
 * the decoder must accept what the encoder produces.
 */
void test_codec_exception_edge_cases() {
    using namespace Modbus;
    using namespace ModbusCodec;

    // ---- Request with FC bit 7 set & a 2-byte PDU ----
    {
        uint8_t _raw[16];
        ByteBuffer raw(_raw, sizeof(_raw));
        raw.push_back(0x01);                        // slaveId
        raw.push_back(0x83); raw.push_back(0x00);   // FC03 | 0x80, "exception code" 0
        ModbusCodec::RTU::appendCRC(raw);
        Frame D;
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_FC, ModbusCodec::RTU::decode(raw, D, REQUEST),
            "RTU: request 83 00 must be rejected");

        raw.clear();
        const uint8_t adu[] = {0x00, 0x01, 0x00, 0x00, 0x00, 0x03, 0x01, 0x83, 0x00};
        for (uint8_t b : adu) raw.push_back(b);
        Frame T;
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_FC, ModbusCodec::TCP::decode(raw, T, REQUEST),
            "TCP: request 83 00 must be rejected");
    }

    // ---- Exception response for an unsupported function code round-trips ----
    {
        Frame F;
        F.clear();
        F.type = RESPONSE;
        F.slaveId = 1;
        F.fc = (FunctionCode)0x2B;
        F.exceptionCode = ILLEGAL_FUNCTION;

        uint8_t _raw[16];
        ByteBuffer raw(_raw, sizeof(_raw));
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, ModbusCodec::RTU::encode(F, raw),
            "RTU: encode exception for FC 0x2B");
        Frame D;
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, ModbusCodec::RTU::decode(raw, D, RESPONSE),
            "RTU: decode exception for FC 0x2B");
        TEST_ASSERT_EQUAL_HEX8(0x2B, (uint8_t)D.fc);
        TEST_ASSERT_EQUAL_HEX8(ILLEGAL_FUNCTION, (uint8_t)D.exceptionCode);

        raw.clear();
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, ModbusCodec::TCP::encode(F, raw, 0x0001),
            "TCP: encode exception for FC 0x2B");
        Frame T;
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, ModbusCodec::TCP::decode(raw, T, RESPONSE),
            "TCP: decode exception for FC 0x2B");
        TEST_ASSERT_EQUAL_HEX8(0x2B, (uint8_t)T.fc);
        TEST_ASSERT_EQUAL_HEX8(ILLEGAL_FUNCTION, (uint8_t)T.exceptionCode);
    }

    // ---- Exception response with exception code 0 is not a valid response ----
    {
        const uint8_t fcs[] = {0x83, 0x86, 0xAB};
        for (uint8_t fc : fcs) {
            uint8_t _raw[16];
            ByteBuffer raw(_raw, sizeof(_raw));
            raw.push_back(0x01);
            raw.push_back(fc); raw.push_back(0x00);
            ModbusCodec::RTU::appendCRC(raw);
            Frame D;
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_EXCEPTION, ModbusCodec::RTU::decode(raw, D, RESPONSE),
                "RTU: exception response with code 0 must be rejected");

            raw.clear();
            const uint8_t adu[] = {0x00, 0x01, 0x00, 0x00, 0x00, 0x03, 0x01, fc, 0x00};
            for (uint8_t b : adu) raw.push_back(b);
            Frame T;
            TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_EXCEPTION, ModbusCodec::TCP::decode(raw, T, RESPONSE),
                "TCP: exception response with code 0 must be rejected");
        }
    }

    // ---- Exception response for function code 0 stays invalid ----
    {
        uint8_t _raw[16];
        ByteBuffer raw(_raw, sizeof(_raw));
        raw.push_back(0x01);
        raw.push_back(0x80); raw.push_back(0x01);
        ModbusCodec::RTU::appendCRC(raw);
        Frame D;
        TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_FC, ModbusCodec::RTU::decode(raw, D, RESPONSE),
            "RTU: exception response 80 01 must be rejected");
    }
}

// ===================================================================================
// FRAME GETTER DESTINATION-LENGTH HANDLING TESTS
// ===================================================================================

/* @brief Frame::getRegisters/getCoils(dst, dstLen) must compare dstLen in size_t.
 * A dstLen >= 65536 must not be truncated to 16 bits (which could spuriously reduce
 * the returned count, e.g. dstLen == 65536 -> 0).
 */
void test_frame_getters_large_dstlen() {
    using namespace Modbus;

    const size_t hugeDstLen = (size_t)0x10000; // 65536: low 16 bits are 0 (the truncation trap)

    // Registers
    {
        Frame f;
        f.clearData();
        uint16_t regs[5] = {1, 2, 3, 4, 5};
        TEST_ASSERT_TRUE_MESSAGE(f.setRegisters(regs, 5), "setRegisters should succeed");

        uint16_t out[5] = {0};
        size_t n = f.getRegisters(out, hugeDstLen);
        TEST_ASSERT_EQUAL_MESSAGE(5, n, "getRegisters must return regCount despite huge dstLen");
        for (int i = 0; i < 5; ++i)
            TEST_ASSERT_EQUAL_HEX16_MESSAGE(regs[i], out[i], "register value preserved");
    }

    // Coils
    {
        Frame f;
        f.clearData();
        bool coils[5] = {true, false, true, true, false};
        TEST_ASSERT_TRUE_MESSAGE(f.setCoils(coils, 5), "setCoils should succeed");

        bool out[5] = {false};
        size_t n = f.getCoils(out, hugeDstLen);
        TEST_ASSERT_EQUAL_MESSAGE(5, n, "getCoils must return regCount despite huge dstLen");
        for (int i = 0; i < 5; ++i)
            TEST_ASSERT_EQUAL_MESSAGE(coils[i], out[i], "coil value preserved");
    }
}

// Regression: the PDU encoder ignored the bytes it couldn't append to a too small buffer: the TCP
// encoder (no CRC to append after it) then returned SUCCESS on a truncated frame.
void test_codec_encode_rejects_truncated() {
    using namespace Modbus;
    Frame F;
    F.type = REQUEST;
    F.fc = WRITE_MULTIPLE_REGISTERS;
    F.slaveId = 1;
    F.regAddress = 0;
    uint16_t regs[10] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    TEST_ASSERT_TRUE(F.setRegisters(regs, 10));
    const size_t pduLen = 1 + 2 + 2 + 1 + 20;

    uint8_t _tcp[ModbusCodec::TCP::MBAP_SIZE + pduLen];
    ByteBuffer tcpShort(_tcp, sizeof(_tcp) - 1);
    TEST_ASSERT_NOT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, ModbusCodec::TCP::encode(F, tcpShort, 1), "truncated TCP frame encoded");
    ByteBuffer tcpFit(_tcp, sizeof(_tcp));
    TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, ModbusCodec::TCP::encode(F, tcpFit, 1), "TCP frame fitting exactly rejected");
    TEST_ASSERT_EQUAL(sizeof(_tcp), tcpFit.size());

    uint8_t _rtu[1 + pduLen + 2];
    ByteBuffer rtuShort(_rtu, 1 + pduLen - 1); // PDU truncated
    TEST_ASSERT_NOT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, ModbusCodec::RTU::encode(F, rtuShort), "truncated RTU frame encoded");
    ByteBuffer rtuFit(_rtu, sizeof(_rtu));
    TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, ModbusCodec::RTU::encode(F, rtuFit), "RTU frame fitting exactly rejected");
}

// Regression: a register response was decoded without bounding its byte count against the frame
// data (125 registers): 254 bytes wrote 127 registers, past Frame::data. The TCP & RTU envelopes
// limit it on the wire, not a direct call.
void test_codec_register_response_bounded() {
    using namespace Modbus;
    uint8_t _pdu[2 + 254];
    _pdu[0] = READ_HOLDING_REGISTERS;
    _pdu[1] = 254;
    for (size_t i = 2; i < sizeof(_pdu); i++) _pdu[i] = 0xAB;

    Frame F;
    ByteBuffer tooLong(static_cast<const uint8_t*>(_pdu), sizeof(_pdu));
    TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_BYTE_COUNT, ModbusCodec::PDU::setFromBytes(tooLong, F, RESPONSE),
                              "register response above 125 registers decoded");

    _pdu[1] = 2 * MAX_REGISTERS_READ;
    ByteBuffer maxLen(static_cast<const uint8_t*>(_pdu), 2 + 2 * MAX_REGISTERS_READ);
    TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::SUCCESS, ModbusCodec::PDU::setFromBytes(maxLen, F, RESPONSE),
                              "register response of 125 registers rejected");
    TEST_ASSERT_EQUAL(MAX_REGISTERS_READ, F.regCount);
}

// Regression: the PDU encoder looped over regCount without bounding it to the frame data: a direct
// call with 130 registers read past Frame::data (the TCP & RTU encoders validate it first).
void test_codec_pdu_encoder_bounds_reg_count() {
    using namespace Modbus;
    Frame F;
    F.type = RESPONSE;
    F.fc = READ_HOLDING_REGISTERS;
    F.slaveId = 1;
    F.regCount = 130;
    uint8_t _buf[300];
    ByteBuffer buf(_buf, sizeof(_buf));
    TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_REG_COUNT, ModbusCodec::PDU::appendToBytes(F, RESPONSE, buf),
                              "130 registers encoded");
    TEST_ASSERT_EQUAL(0, buf.size());
}

// Regression: a read-only ByteBuffer (const source, slice) could still be written through
// write_at(), pop_front(), push_back() & a growing resize()
void test_bytebuffer_read_only_not_writable() {
    using Modbus::ByteBuffer;
    uint8_t _src[4] = {1, 2, 3, 4};
    ByteBuffer ro(static_cast<const uint8_t*>(_src), sizeof(_src));
    const uint8_t two[2] = {9, 9};
    TEST_ASSERT_FALSE_MESSAGE(ro.write_at(0, 9), "byte written to a read-only buffer");
    TEST_ASSERT_FALSE_MESSAGE(ro.write_at(0, two, 2), "bytes written to a read-only buffer");
    TEST_ASSERT_FALSE_MESSAGE(ro.pop_front(1), "read-only buffer shifted");
    TEST_ASSERT_TRUE(ro.trim(2)); // Size changes that write nothing stay allowed
    TEST_ASSERT_TRUE(ro.resize(1));
    ro.clear();
    TEST_ASSERT_FALSE_MESSAGE(ro.push_back(9), "byte appended to a read-only buffer");
    TEST_ASSERT_FALSE_MESSAGE(ro.push_back(two, 2), "bytes appended to a read-only buffer");
    TEST_ASSERT_FALSE_MESSAGE(ro.resize(4), "read-only buffer grown (zero-filled)");
    TEST_ASSERT_EQUAL_UINT8(1, _src[0]);
    TEST_ASSERT_EQUAL_UINT8(2, _src[1]);
    TEST_ASSERT_EQUAL_UINT8(3, _src[2]);
    TEST_ASSERT_EQUAL_UINT8(4, _src[3]);

    uint8_t _rw[4];
    ByteBuffer rw(_rw, sizeof(_rw));
    TEST_ASSERT_TRUE(rw.push_back(two, 2));
    ByteBuffer view = rw.slice(0, 2);
    TEST_ASSERT_FALSE_MESSAGE(view.write_at(0, 7), "slice wrote to its source buffer");
    TEST_ASSERT_EQUAL_UINT8(9, rw[0]);
}

// Regression: bound checks written as "index + length > limit" wrapped around for huge values and
// let the access through. Before the fix the first two cases failed, the next ones crashed (huge
// copy), hence this test runs last.
void test_bounds_checks_dont_wrap() {
    using namespace Modbus;
    uint8_t _raw[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    ByteBuffer view(static_cast<const uint8_t*>(_raw), sizeof(_raw));
    TEST_ASSERT_EQUAL_MESSAGE(sizeof(_raw) - 1, view.slice(1, SIZE_MAX).size(), "slice past the end");

    Frame F;
    F.regCount = 7;
    const uint16_t regs[2] = {0xDEAD, 0xBEEF};
    TEST_ASSERT_FALSE_MESSAGE(F.setRegisters(regs, 2, SIZE_MAX), "registers set at a wrapped index");
    TEST_ASSERT_EQUAL(7, F.regCount);
    const bool coils[2] = {true, true};
    TEST_ASSERT_FALSE_MESSAGE(F.setCoils(coils, 2, SIZE_MAX), "coils set at a wrapped index");

    uint8_t _buf[8];
    ByteBuffer buf(_buf, sizeof(_buf));
    TEST_ASSERT_TRUE(buf.push_back(0x00));
    TEST_ASSERT_FALSE_MESSAGE(buf.push_back(_raw, SIZE_MAX), "push_back of a wrapped length");
    TEST_ASSERT_FALSE_MESSAGE(buf.write_at(1, _raw, SIZE_MAX), "write_at of a wrapped length");
    TEST_ASSERT_EQUAL(1, buf.size());

    // Typed accessors & vector coils: getters first (they read past data and returned true before
    // the fix), setters then (they crashed)
    Frame G;
    const uint16_t five[5] = {1, 2, 3, 4, 5};
    TEST_ASSERT_TRUE(G.setRegisters(five, 5));
    uint32_t u32 = 0;
    float f32 = 0;
    uint16_t u16 = 0;
    TEST_ASSERT_FALSE_MESSAGE(G.getUint32(u32, SIZE_MAX), "getUint32 at a wrapped index");
    TEST_ASSERT_FALSE_MESSAGE(G.getFloat(f32, SIZE_MAX), "getFloat at a wrapped index");
    TEST_ASSERT_FALSE_MESSAGE(G.getUint16(u16, SIZE_MAX), "getUint16 at a wrapped index");
    TEST_ASSERT_EQUAL_MESSAGE(0, G.setUint32(42, SIZE_MAX), "setUint32 at a wrapped index");
    TEST_ASSERT_EQUAL_MESSAGE(0, G.setFloat(1.0f, SIZE_MAX), "setFloat at a wrapped index");
    TEST_ASSERT_EQUAL_MESSAGE(0, G.setUint16(42, SIZE_MAX), "setUint16 at a wrapped index");
    TEST_ASSERT_FALSE_MESSAGE(G.setCoils(std::vector<bool>{true, true}, SIZE_MAX), "vector coils set at a wrapped index");
    TEST_ASSERT_EQUAL(5, G.regCount);
}

void test_empty_buffer_copies() {
    using namespace Modbus;
    const auto empty = packRegisters(std::vector<uint16_t>{});
    for (auto word : empty) TEST_ASSERT_EQUAL(0, word);

    ByteBuffer emptyView(static_cast<uint8_t*>(nullptr), 0);
    TEST_ASSERT_TRUE(emptyView.empty());
    uint8_t bytes[2];
    ByteBuffer buf(bytes, sizeof(bytes));
    bytes[0] = 42;
    TEST_ASSERT_TRUE(buf.push_back(nullptr, 0));
    TEST_ASSERT_TRUE(buf.write_at(0, nullptr, 0));
    TEST_ASSERT_FALSE(buf.push_back(nullptr, 1));
    TEST_ASSERT_FALSE(buf.write_at(0, nullptr, 1));
    TEST_ASSERT_TRUE(buf.empty());
    TEST_ASSERT_EQUAL(42, bytes[0]);
}

void test_frame_packs_in_place() {
    using namespace Modbus;
    Frame f;
    f.data.fill(0xffff);
    f.data[1] = 123;
    f.data[2] = 456;
    TEST_ASSERT_TRUE(f.setRegisters(f.data.data() + 1, 2));
    TEST_ASSERT_EQUAL(2, f.regCount);
    TEST_ASSERT_EQUAL(123, f.data[0]);
    TEST_ASSERT_EQUAL(456, f.data[1]);
    TEST_ASSERT_EQUAL(0, f.data[2] | f.data.back());
    TEST_ASSERT_TRUE(f.setRegisters(f.data.data(), 2, 1));
    TEST_ASSERT_EQUAL(123, f.data[1]);
    TEST_ASSERT_EQUAL(456, f.data[2]);

    f.data.fill(0xffff);
    f.data[0] = 0;
    f.data[16] = 0;
    TEST_ASSERT_TRUE(f.setCoils(f.data.data(), 18));
    TEST_ASSERT_EQUAL(18, f.regCount);
    TEST_ASSERT_EQUAL_HEX16(0xfffe, f.data[0]);
    TEST_ASSERT_EQUAL_HEX16(2, f.data[1]);
    TEST_ASSERT_EQUAL(0, f.data[2] | f.data.back());
    const bool flags[] = {true, false, true};
    TEST_ASSERT_TRUE(f.setCoils(flags, 3));
    TEST_ASSERT_TRUE(f.data == packCoils({1, 0, 1}));
    TEST_ASSERT_TRUE(f.setRegisters({}));
    TEST_ASSERT_EQUAL(0, f.regCount);
    TEST_ASSERT_EQUAL(0, f.data[0]);
}

void test_frame_coil_inputs_and_reuse() {
    using namespace Modbus;
    Frame f;
    TEST_ASSERT_TRUE(f.setCoils({1, 0, 1}));
    TEST_ASSERT_EQUAL(3, f.regCount);
    TEST_ASSERT_EQUAL_HEX16(5, f.data[0]);
    TEST_ASSERT_TRUE(f.data == packCoils({true, false, true}));
    TEST_ASSERT_TRUE(f.setCoils({1}));
    TEST_ASSERT_EQUAL(1, f.regCount);
    TEST_ASSERT_EQUAL_HEX16(1, f.data[0]);

    std::vector<uint16_t> bits(19, 0xffff);
    TEST_ASSERT_TRUE(f.setCoils(bits));
    TEST_ASSERT_TRUE(f.data == packCoils(bits.data(), bits.size()));
    TEST_ASSERT_EQUAL_HEX16(7, f.data[1]);
    const bool patch[] = {false, true, false};
    TEST_ASSERT_TRUE(f.setCoils(patch, 3, 15));
    TEST_ASSERT_EQUAL_HEX16(0x7fff, f.data[0]);
    TEST_ASSERT_EQUAL_HEX16(5, f.data[1]);
    TEST_ASSERT_TRUE(f.setCoils(std::vector<bool>{true, false}, 15));
    TEST_ASSERT_EQUAL_HEX16(0xffff, f.data[0]);
    TEST_ASSERT_EQUAL_HEX16(4, f.data[1]);
    const auto saved = f.data;
    TEST_ASSERT_FALSE(f.setCoils(patch, 0));
    TEST_ASSERT_FALSE(f.setCoils(static_cast<const bool*>(nullptr), 1));
    TEST_ASSERT_FALSE(f.setCoils(patch, 3, FRAME_DATASIZE * 16 - 2));
    TEST_ASSERT_FALSE(f.setCoils(std::vector<bool>(FRAME_DATASIZE * 16 + 1, true)));
    TEST_ASSERT_EQUAL(19, f.regCount);
    TEST_ASSERT_TRUE(f.data == saved);
    TEST_ASSERT_TRUE(f.setCoils({}));
    TEST_ASSERT_EQUAL(0, f.regCount);
    TEST_ASSERT_TRUE(f.data == packCoils({}));
    TEST_ASSERT_EQUAL_HEX16(0, f.data[0] | f.data[1]);

    uint16_t regs[] = {12, 34};
    TEST_ASSERT_TRUE(f.setRegisters(regs, 2));
    TEST_ASSERT_FALSE(f.setRegisters(regs, 0));
    TEST_ASSERT_EQUAL(2, f.regCount);
    TEST_ASSERT_EQUAL(34, f.data[1]);
    TEST_ASSERT_TRUE(f.setRegisters(std::vector<uint16_t>{}));
    TEST_ASSERT_EQUAL(0, f.regCount);
    TEST_ASSERT_EQUAL_HEX16(0, f.data[0] | f.data[1]);
}

// Regression: isValid(FunctionCode) checked a range, and accepted 0x00 & 0x07 to 0x0E, which aren't
// supported: a frame carrying one passed the function code check (wrong error reported)
void test_function_code_validity() {
    using namespace Modbus;
    const uint8_t supported[] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x0F, 0x10};
    for (int fc = 0; fc <= 0xFF; fc++) {
        bool expected = false;
        for (uint8_t s : supported) expected |= (s == fc);
        TEST_ASSERT_EQUAL_MESSAGE(expected, isValid(static_cast<FunctionCode>(fc)), "isValid(FunctionCode) wrong");
    }

    Frame F;
    F.clear();
    F.type = REQUEST;
    F.slaveId = 1;
    F.fc = static_cast<FunctionCode>(0x07);
    F.regCount = 1;
    TEST_ASSERT_EQUAL_MESSAGE(ModbusCodec::ERR_INVALID_FC, ModbusCodec::isValidFrame(F), "FC 0x07 not reported as invalid");
}

void test_codec_rejects_impossible_response_counts() {
    using namespace Modbus;
    using namespace ModbusCodec;
    for (uint8_t fc : {3, 4, 15, 16}) {
        for (bool tcp : {false, true}) {
            uint8_t raw[12];
            ByteBuffer bytes(raw, sizeof(raw));
            if (tcp) {
                const uint8_t header[] = {0, 9, 0, 0, 0, uint8_t(fc < 5 ? 3 : 6)};
                bytes.push_back(header, sizeof(header));
            }
            bytes.push_back(1);
            bytes.push_back(fc);
            bytes.resize(bytes.size() + (fc < 5 ? 1 : 4));
            if (!tcp) RTU::appendCRC(bytes);
            Frame frame;
            const auto result = tcp ? TCP::decode(bytes, frame, RESPONSE) : RTU::decode(bytes, frame, RESPONSE);
            TEST_ASSERT_EQUAL(ERR_INVALID_REG_COUNT, result);
            TEST_ASSERT_EQUAL(RESPONSE, frame.type);
            TEST_ASSERT_EQUAL(1, frame.slaveId);
            TEST_ASSERT_EQUAL(fc, frame.fc);
            TEST_ASSERT_EQUAL(0, frame.regCount);
        }
    }
}

void test_tcp_exception_and_header_buffers() {
    using namespace Modbus;
    using namespace ModbusCodec;
    const uint8_t original[] = {0, 9, 0, 0, 0, 3, 1, 0x83, 2};
    ByteBuffer input(original, sizeof(original));
    Frame frame;
    frame.regAddress = 123;
    frame.regCount = 7;
    frame.data[0] = 42;
    TEST_ASSERT_EQUAL(SUCCESS, TCP::decode(input, frame, RESPONSE));
    TEST_ASSERT_EQUAL(ILLEGAL_DATA_ADDRESS, frame.exceptionCode);
    TEST_ASSERT_EQUAL(0, frame.regAddress);
    TEST_ASSERT_EQUAL(0, frame.regCount);
    TEST_ASSERT_EQUAL(0, frame.data[0]);
    TEST_ASSERT_FALSE(TCP::buildException(5, 1, READ_COILS, ILLEGAL_DATA_ADDRESS, input));

    uint8_t raw[9];
    ByteBuffer output(raw, sizeof(raw));
    TCP::MBAP header{0x1234, 0, 6, 1};
    header.writeToBytes(output, SIZE_MAX);
    TEST_ASSERT_EQUAL(0, output.size());
    header.writeToBytes(output, 2);
    TEST_ASSERT_EQUAL(9, output.size());
    TEST_ASSERT_EQUAL(0x12, output[2]);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_function_code_validity);
    RUN_TEST(test_codec_rtu);
    RUN_TEST(test_codec_tcp);
    RUN_TEST(test_codec_encode_rejects_truncated);
    RUN_TEST(test_codec_register_response_bounded);
    RUN_TEST(test_codec_read_coils_bytecount_overflow);
    RUN_TEST(test_codec_write_multiple_regcount_validation);
    RUN_TEST(test_codec_exception_edge_cases);
    RUN_TEST(test_codec_rejects_impossible_response_counts);
    RUN_TEST(test_tcp_exception_and_header_buffers);
    RUN_TEST(test_frame_getters_large_dstlen);
    RUN_TEST(test_conversion_float_operations);
    RUN_TEST(test_conversion_uint32_operations);
    RUN_TEST(test_conversion_int32_operations);
    RUN_TEST(test_conversion_uint16_operations);
    RUN_TEST(test_conversion_int16_operations);
    RUN_TEST(test_conversion_regcount_auto_increment);
    RUN_TEST(test_conversion_boundary_conditions);
    RUN_TEST(test_conversion_mixed_data_types);
    RUN_TEST(test_conversion_overwrite_scenarios);
    RUN_TEST(test_conversion_extreme_values);
    RUN_TEST(test_conversion_invalid_parameters);
    RUN_TEST(test_conversion_endianness_consistency);
    RUN_TEST(test_conversion_capacity_limits);
    RUN_TEST(test_conversion_insufficient_data);
    RUN_TEST(test_conversion_mixed_with_raw_api);
    RUN_TEST(test_codec_pdu_encoder_bounds_reg_count);
    RUN_TEST(test_bytebuffer_read_only_not_writable);
    RUN_TEST(test_empty_buffer_copies);
    RUN_TEST(test_frame_packs_in_place);
    RUN_TEST(test_frame_coil_inputs_and_reuse);
    RUN_TEST(test_bounds_checks_dont_wrap); // Last: crashed before the fix
    UNITY_END();
}