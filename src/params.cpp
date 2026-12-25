#include "mavgs/params.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>

namespace mavgs {

namespace {

bool finite_float(float value) { return std::isfinite(value); }

std::uint32_t float_bits(float value) {
  std::uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof bits);
  return bits;
}

float bits_float(std::uint32_t bits) {
  float value = 0.0F;
  std::memcpy(&value, &bits, sizeof value);
  return value;
}

std::int64_t type_min(MavParamType type) {
  switch (type) {
    case MavParamType::Uint8:
    case MavParamType::Uint16:
    case MavParamType::Uint32: return 0;
    case MavParamType::Int8: return -128;
    case MavParamType::Int16: return -32768;
    case MavParamType::Int32: return std::numeric_limits<std::int32_t>::min();
    default: return 0;
  }
}

std::uint64_t type_max_unsigned(MavParamType type) {
  switch (type) {
    case MavParamType::Uint8: return 255;
    case MavParamType::Uint16: return 65535;
    case MavParamType::Uint32: return 4294967295ULL;
    case MavParamType::Int8: return 127;
    case MavParamType::Int16: return 32767;
    case MavParamType::Int32: return 2147483647ULL;
    default: return 0;
  }
}

[[noreturn]] void throw_type(MavParamType type, const char* what) {
  throw std::invalid_argument(std::string(what) + " (" + param_type_name(type) + ")");
}

double decode_integer_bytewise(float wire, MavParamType type) {
  const std::uint32_t bits = float_bits(wire);
  switch (type) {
    case MavParamType::Uint8: return static_cast<double>(bits & 0xFFU);
    case MavParamType::Int8: return static_cast<double>(static_cast<std::int8_t>(bits & 0xFFU));
    case MavParamType::Uint16: return static_cast<double>(bits & 0xFFFFU);
    case MavParamType::Int16: return static_cast<double>(static_cast<std::int16_t>(bits & 0xFFFFU));
    case MavParamType::Uint32: return static_cast<double>(bits);
    case MavParamType::Int32: return static_cast<double>(static_cast<std::int32_t>(bits));
    default: throw_type(type, "unsupported parameter type");
  }
}

float encode_integer_bytewise(double value, MavParamType type) {
  std::uint32_t bits = 0;
  switch (type) {
    case MavParamType::Uint8: bits = static_cast<std::uint8_t>(value); break;
    case MavParamType::Int8:
      bits = static_cast<std::uint8_t>(static_cast<std::int8_t>(value));
      break;
    case MavParamType::Uint16: bits = static_cast<std::uint16_t>(value); break;
    case MavParamType::Int16:
      bits = static_cast<std::uint16_t>(static_cast<std::int16_t>(value));
      break;
    case MavParamType::Uint32: bits = static_cast<std::uint32_t>(value); break;
    case MavParamType::Int32:
      bits = static_cast<std::uint32_t>(static_cast<std::int32_t>(value));
      break;
    default: throw_type(type, "unsupported parameter type");
  }
  return bits_float(bits);
}

double decode_integer_cast(float wire, MavParamType type) {
  // Converting an out-of-range float to an integer is undefined, so check the value the vehicle sent first.
  const auto value = static_cast<double>(wire);
  if (value != std::trunc(value) || value < static_cast<double>(type_min(type)) ||
      value > static_cast<double>(type_max_unsigned(type))) {
    throw_type(type, "parameter value is not an integer in range");
  }
  switch (type) {
    case MavParamType::Uint8: return static_cast<double>(static_cast<std::uint8_t>(wire));
    case MavParamType::Int8: return static_cast<double>(static_cast<std::int8_t>(wire));
    case MavParamType::Uint16: return static_cast<double>(static_cast<std::uint16_t>(wire));
    case MavParamType::Int16: return static_cast<double>(static_cast<std::int16_t>(wire));
    case MavParamType::Uint32: return static_cast<double>(static_cast<std::uint32_t>(wire));
    case MavParamType::Int32: return static_cast<double>(static_cast<std::int32_t>(wire));
    default: throw_type(type, "unsupported parameter type");
  }
}

bool integer_in_range(double value, MavParamType type) {
  if (value < static_cast<double>(type_min(type))) return false;
  if (type == MavParamType::Uint32) return value <= 4294967295.0;
  return value <= static_cast<double>(type_max_unsigned(type));
}

std::string trim(std::string text) {
  const auto not_space = [](unsigned char c) { return c != ' ' && c != '\t' && c != '\r'; };
  while (!text.empty() && !not_space(static_cast<unsigned char>(text.front()))) text.erase(text.begin());
  while (!text.empty() && !not_space(static_cast<unsigned char>(text.back()))) text.pop_back();
  return text;
}

std::vector<std::string> split_tabs(const std::string& text) {
  std::vector<std::string> fields;
  std::string field;
  for (const char c : text) {
    if (c == '\t') {
      fields.push_back(trim(field));
      field.clear();
    } else {
      field.push_back(c);
    }
  }
  fields.push_back(trim(field));
  return fields;
}

double parse_number(const std::string& token, int line, const char* what) {
  char* end = nullptr;
  const double value = std::strtod(token.c_str(), &end);
  if (token.empty() || *end != '\0' || !std::isfinite(value)) {
    throw ParamParseError(line, std::string("invalid ") + what + " '" + token + "'");
  }
  return value;
}

std::uint8_t parse_id(const std::string& token, int line, const char* what) {
  const double value = parse_number(token, line, what);
  if (value < 0 || value > 255 || value != std::trunc(value)) {
    throw ParamParseError(line, std::string(what) + " " + token + " out of range [0, 255]");
  }
  return static_cast<std::uint8_t>(value);
}

MavParamType parse_type(const std::string& token, int line) {
  const double value = parse_number(token, line, "type");
  if (value != std::trunc(value) || value < 1 || value > 10) {
    throw ParamParseError(line, "invalid type '" + token + "'");
  }
  const auto type = static_cast<MavParamType>(static_cast<std::uint8_t>(value));
  if (type == MavParamType::Uint64 || type == MavParamType::Int64 || type == MavParamType::Real64) {
    throw ParamParseError(line, std::string("64-bit parameter type ") + param_type_name(type) +
                                    " is not supported");
  }
  if (!is_supported_param_type(static_cast<std::uint8_t>(type))) {
    throw ParamParseError(line, "unsupported type '" + token + "'");
  }
  return type;
}

void check_name(const std::string& name, int line) {
  if (name.empty()) throw ParamParseError(line, "parameter name is empty");
  if (name.size() > kParamIdMax) {
    throw ParamParseError(line, "parameter name '" + name + "' is longer than 16 characters");
  }
  if (name.find('\0') != std::string::npos) {
    throw ParamParseError(line, "parameter name contains a NUL");
  }
}

}  // namespace

ParamEncoding encoding_for_autopilot(std::uint8_t autopilot) {
  if (autopilot == static_cast<std::uint8_t>(MavAutopilot::Ardupilot)) return ParamEncoding::Cast;
  return ParamEncoding::Bytewise;
}

bool is_supported_param_type(std::uint8_t type) {
  switch (static_cast<MavParamType>(type)) {
    case MavParamType::Uint8:
    case MavParamType::Int8:
    case MavParamType::Uint16:
    case MavParamType::Int16:
    case MavParamType::Uint32:
    case MavParamType::Int32:
    case MavParamType::Real32: return true;
    default: return false;
  }
}

bool is_integer_param_type(MavParamType type) {
  return type != MavParamType::Real32 && is_supported_param_type(static_cast<std::uint8_t>(type));
}

const char* param_type_name(MavParamType type) {
  switch (type) {
    case MavParamType::Uint8: return "UINT8";
    case MavParamType::Int8: return "INT8";
    case MavParamType::Uint16: return "UINT16";
    case MavParamType::Int16: return "INT16";
    case MavParamType::Uint32: return "UINT32";
    case MavParamType::Int32: return "INT32";
    case MavParamType::Uint64: return "UINT64";
    case MavParamType::Int64: return "INT64";
    case MavParamType::Real32: return "REAL32";
    case MavParamType::Real64: return "REAL64";
  }
  return "UNKNOWN";
}

bool param_value_fits_type(double value, MavParamType type) {
  if (!std::isfinite(value)) return false;
  if (type == MavParamType::Uint64 || type == MavParamType::Int64 || type == MavParamType::Real64) {
    return false;
  }
  if (!is_supported_param_type(static_cast<std::uint8_t>(type))) return false;
  if (type == MavParamType::Real32) return finite_float(static_cast<float>(value));
  return value == std::trunc(value) && integer_in_range(value, type);
}

bool param_value_fits(double value, MavParamType type, ParamEncoding encoding) {
  if (!param_value_fits_type(value, type)) return false;
  try {
    const auto wire = encode_param_value(value, type, encoding);
    const double back = decode_param_value(wire, type, encoding);
    if (type == MavParamType::Real32) return true;
    return back == value;
  } catch (const std::invalid_argument&) {
    return false;
  }
}

float encode_param_value(double value, MavParamType type, ParamEncoding encoding) {
  if (type == MavParamType::Uint64 || type == MavParamType::Int64 || type == MavParamType::Real64) {
    throw std::invalid_argument(std::string("64-bit parameter type ") + param_type_name(type) +
                                " is not supported");
  }
  if (!is_supported_param_type(static_cast<std::uint8_t>(type))) {
    throw std::invalid_argument("unsupported parameter type");
  }
  if (!std::isfinite(value)) throw std::invalid_argument("parameter value is not finite");
  if (type == MavParamType::Real32) {
    const auto narrowed = static_cast<float>(value);
    if (!finite_float(narrowed)) throw std::invalid_argument("value does not fit REAL32");
    return narrowed;
  }
  if (value != std::trunc(value) || !integer_in_range(value, type)) {
    throw std::invalid_argument(std::string("value does not fit ") + param_type_name(type));
  }
  const auto wire =
      encoding == ParamEncoding::Bytewise ? encode_integer_bytewise(value, type) : static_cast<float>(value);
  const double back = encoding == ParamEncoding::Bytewise ? decode_integer_bytewise(wire, type)
                                                          : decode_integer_cast(wire, type);
  if (back != value) {
    throw std::invalid_argument(std::string("value does not fit ") + param_type_name(type) +
                                " without rounding");
  }
  return wire;
}

double decode_param_value(float wire, MavParamType type, ParamEncoding encoding) {
  if (type == MavParamType::Uint64 || type == MavParamType::Int64 || type == MavParamType::Real64) {
    throw std::invalid_argument(std::string("64-bit parameter type ") + param_type_name(type) +
                                " is not supported");
  }
  if (!is_supported_param_type(static_cast<std::uint8_t>(type))) {
    throw std::invalid_argument("unsupported parameter type " + std::to_string(static_cast<int>(type)));
  }
  if (type == MavParamType::Real32) {
    if (!finite_float(wire)) throw std::invalid_argument("REAL32 parameter value is not finite");
    return static_cast<double>(wire);
  }
  if (encoding == ParamEncoding::Bytewise) return decode_integer_bytewise(wire, type);
  if (!finite_float(wire)) throw std::invalid_argument("parameter value is not finite");
  return decode_integer_cast(wire, type);
}

std::string format_param_value(const Param& param) {
  char buffer[64];
  if (param.type == MavParamType::Real32) {
    std::snprintf(buffer, sizeof buffer, "%.9g", param.value);
  } else {
    std::snprintf(buffer, sizeof buffer, "%.0f", param.value);
  }
  return buffer;
}

std::vector<Param> parse_params(std::istream& in) {
  std::vector<Param> params;
  std::string text;
  int line = 0;
  while (std::getline(in, text)) {
    ++line;
    if (!text.empty() && text.back() == '\r') text.pop_back();
    if (const auto hash = text.find('#'); hash != std::string::npos) text.resize(hash);
    if (text.empty()) continue;
    const auto fields = split_tabs(text);
    if (fields.size() != 5) {
      throw ParamParseError(line, "expected vehicle-id, component-id, name, value, type separated by tabs");
    }
    Param param;
    param.system = parse_id(fields[0], line, "vehicle-id");
    param.component = parse_id(fields[1], line, "component-id");
    param.name = fields[2];
    check_name(param.name, line);
    param.type = parse_type(fields[4], line);
    param.value = parse_number(fields[3], line, "value");
    if (!param_value_fits_type(param.value, param.type)) {
      throw ParamParseError(line, "value " + fields[3] + " does not fit " + param_type_name(param.type));
    }
    if (param.type == MavParamType::Real32) {
      // cppcheck-suppress suspiciousFloatingPointCast ; narrowing to the REAL32 wire precision is intended
      param.value = static_cast<double>(static_cast<float>(param.value));
    }
    if (find_param(params, param.name) != nullptr) {
      throw ParamParseError(line, "duplicate parameter '" + param.name + "'");
    }
    params.push_back(param);
    if (params.size() > kMaxParams) {
      throw ParamParseError(line, "too many parameters (max " + std::to_string(kMaxParams) + ")");
    }
  }
  return params;
}

std::vector<Param> load_params(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot open parameter file: " + path);
  return parse_params(in);
}

std::string format_params(const std::vector<Param>& params) {
  std::ostringstream out;
  out << "# Onboard parameters\n#\n# MAV ID\tCOMPONENT ID\tPARAM NAME\tVALUE\tTYPE\n";
  for (const Param& param : params) {
    if (param.name.empty() || param.name.size() > kParamIdMax) {
      throw std::runtime_error("parameter '" + param.name + "' cannot be expressed in the .params format");
    }
    if (!is_supported_param_type(static_cast<std::uint8_t>(param.type))) {
      throw std::runtime_error("parameter '" + param.name + "' has unsupported type " +
                               param_type_name(param.type));
    }
    out << static_cast<int>(param.system) << '\t' << static_cast<int>(param.component) << '\t' << param.name
        << '\t' << format_param_value(param) << '\t' << static_cast<int>(param.type) << '\n';
  }
  return out.str();
}

void save_params(const std::string& path, const std::vector<Param>& params) {
  const std::string text = format_params(params);
  std::ofstream out(path);
  out << text;
  out.close();
  if (!out) throw std::runtime_error("cannot write parameter file: " + path);
}

const Param* find_param(const std::vector<Param>& params, const std::string& name) {
  const auto it = std::find_if(params.begin(), params.end(),
                               [&name](const Param& param) { return param.name == name; });
  return it == params.end() ? nullptr : &*it;
}

std::vector<std::string> params_difference(const std::vector<Param>& file,
                                           const std::vector<Param>& vehicle) {
  std::vector<std::string> diffs;
  for (const Param& expected : file) {
    const Param* actual = find_param(vehicle, expected.name);
    if (actual == nullptr) {
      diffs.push_back(expected.name + ": not on vehicle");
      continue;
    }
    if (expected.type != actual->type) {
      diffs.push_back(expected.name + ": type file " + param_type_name(expected.type) + " vehicle " +
                      param_type_name(actual->type));
    }
    if (expected.value != actual->value) {
      diffs.push_back(expected.name + ": file " + format_param_value(expected) + " vehicle " +
                      format_param_value(*actual));
    }
  }
  for (const Param& actual : vehicle) {
    if (find_param(file, actual.name) == nullptr) diffs.push_back(actual.name + ": not in file");
  }
  return diffs;
}

std::optional<std::string> validate_param_load(const std::vector<Param>& file,
                                               const std::vector<Param>& vehicle,
                                               ParamEncoding encoding) {
  std::string unknown;
  for (const Param& param : file) {
    const Param* current = find_param(vehicle, param.name);
    if (current == nullptr) {
      if (!unknown.empty()) unknown += ", ";
      unknown += param.name;
      continue;
    }
    if (param.type != current->type) {
      return param.name + ": file type " + param_type_name(param.type) + " does not match vehicle type " +
             param_type_name(current->type);
    }
    if (!param_value_fits(param.value, current->type, encoding)) {
      return param.name + ": value does not fit " + param_type_name(current->type);
    }
  }
  if (!unknown.empty()) return "unknown parameter(s): " + unknown;
  return std::nullopt;
}

std::vector<Param> params_to_set(const std::vector<Param>& file, const std::vector<Param>& vehicle) {
  std::vector<Param> out;
  for (const Param& param : file) {
    const Param* current = find_param(vehicle, param.name);
    if (current != nullptr && current->value != param.value) {
      Param next = *current;
      next.value = param.value;
      out.push_back(next);
    }
  }
  return out;
}

void ParamManager::fail(std::string reason) {
  state_ = State::Failed;
  error_ = std::move(reason);
}

void ParamManager::reset_transfer() {
  error_.clear();
  mismatch_.clear();
  retries_ = 0;
  set_after_read_ = false;
}

std::vector<Message> ParamManager::request(const Message& message, std::uint64_t now_us) {
  retries_ = 0;
  last_tx_us_ = now_us;
  last_tx_ = message;
  return {last_tx_};
}

Message ParamManager::request_list() const {
  return ParamRequestList{target_system_, target_component_};
}

Message ParamManager::request_read_index(std::uint16_t index) const {
  ParamRequestRead m;
  m.param_index = static_cast<std::int16_t>(index);
  m.target_system = target_system_;
  m.target_component = target_component_;
  return m;
}

Message ParamManager::request_read_name(const std::string& name) const {
  ParamRequestRead m;
  m.param_index = -1;
  m.target_system = target_system_;
  m.target_component = target_component_;
  m.param_id = name;
  return m;
}

Message ParamManager::make_set(const Param& param) const {
  ParamSet m;
  m.param_value = encode_param_value(param.value, param.type, encoding_);
  m.target_system = target_system_;
  m.target_component = target_component_;
  m.param_id = param.name;
  m.param_type = static_cast<std::uint8_t>(param.type);
  return m;
}

bool ParamManager::decode_value(const ParamValue& wire, Param& out) {
  if (wire.param_id.empty() || wire.param_id.size() > kParamIdMax) {
    fail("parameter name is empty or longer than 16 characters");
    return false;
  }
  const auto type = static_cast<MavParamType>(wire.param_type);
  try {
    out.system = target_system_;
    out.component = target_component_;
    out.name = wire.param_id;
    out.type = type;
    out.value = decode_param_value(wire.param_value, type, encoding_);
  } catch (const std::invalid_argument& e) {
    fail(std::string(wire.param_id) + ": " + e.what());
    return false;
  }
  return true;
}

std::optional<std::uint16_t> ParamManager::first_missing() const {
  for (std::size_t i = 0; i < have_.size(); ++i) {
    if (have_[i] == 0) return static_cast<std::uint16_t>(i);
  }
  return std::nullopt;
}

void ParamManager::remember(const Param& param) {
  for (Param& existing : params_) {
    if (existing.name == param.name) {
      existing = param;
      return;
    }
  }
  params_.push_back(param);
}

void ParamManager::store_listed(const Param& param, std::uint16_t index, std::uint16_t count) {
  if (total_ == 0) {
    if (count > kMaxParams) {
      fail("vehicle reports " + std::to_string(count) + " parameters (max " + std::to_string(kMaxParams) +
           ")");
      return;
    }
    total_ = count;
    params_.assign(count, Param{});
    have_.assign(count, 0);
    received_ = 0;
  } else if (count != total_) {
    fail("parameter count changed during download");
    return;
  }
  if (index >= total_) return;
  Param stored = param;
  stored.system = target_system_;
  stored.component = target_component_;
  if (have_[index] == 0) {
    ++received_;
    retries_ = 0;
  }
  have_[index] = 1;
  params_[index] = stored;
}

std::vector<Message> ParamManager::start_list(std::uint64_t now_us) {
  reset_transfer();
  params_.clear();
  have_.clear();
  result_ = {};
  total_ = 0;
  received_ = 0;
  pending_name_.clear();
  state_ = State::Listing;
  return request(request_list(), now_us);
}

std::vector<Message> ParamManager::start_read(std::string name, std::uint64_t now_us) {
  reset_transfer();
  result_ = {};
  if (name.empty() || name.size() > kParamIdMax) {
    fail("parameter name is empty or longer than 16 characters");
    return {};
  }
  pending_name_ = std::move(name);
  state_ = State::Reading;
  return request(request_read_name(pending_name_), now_us);
}

std::vector<Message> ParamManager::begin_set(std::uint64_t now_us) {
  const Param* known = find_param(params_, pending_name_);
  if (known == nullptr) {
    set_after_read_ = true;
    state_ = State::Reading;
    return request(request_read_name(pending_name_), now_us);
  }
  if (!param_value_fits(pending_value_, known->type, encoding_)) {
    fail(pending_name_ + ": value does not fit " + param_type_name(known->type));
    return {};
  }
  result_ = *known;
  result_.value = pending_value_;
  if (known->type == MavParamType::Real32) {
    // cppcheck-suppress suspiciousFloatingPointCast ; narrowing to the REAL32 wire precision is intended
    result_.value = static_cast<double>(static_cast<float>(pending_value_));
    pending_value_ = result_.value;
  }
  pending_type_ = known->type;
  state_ = State::Setting;
  return request(make_set(result_), now_us);
}

std::vector<Message> ParamManager::start_set(std::string name, double value, std::uint64_t now_us) {
  reset_transfer();
  result_ = {};
  if (name.empty() || name.size() > kParamIdMax) {
    fail("parameter name is empty or longer than 16 characters");
    return {};
  }
  pending_name_ = std::move(name);
  pending_value_ = value;
  return begin_set(now_us);
}

std::vector<Message> ParamManager::on_listed_value(const ParamValue& value, std::uint64_t now_us) {
  Param decoded;
  if (!decode_value(value, decoded)) return {};
  if (value.param_count == 0) {
    params_.clear();
    have_.clear();
    total_ = 0;
    received_ = 0;
    state_ = State::Done;
    return {};
  }
  store_listed(decoded, value.param_index, value.param_count);
  if (state_ == State::Failed) return {};
  last_tx_us_ = now_us;  // a flowing stream postpones the retry
  if (total_ > 0 && received_ == total_) {
    state_ = State::Done;
    return {};
  }
  if (state_ == State::Fetching) {
    if (const auto missing = first_missing()) return request(request_read_index(*missing), now_us);
  }
  return {};
}

std::vector<Message> ParamManager::on_read_value(const ParamValue& value, std::uint64_t now_us) {
  if (value.param_id != pending_name_) return {};
  Param decoded;
  if (!decode_value(value, decoded)) return {};
  remember(decoded);
  result_ = decoded;
  if (set_after_read_) {
    set_after_read_ = false;
    return begin_set(now_us);
  }
  state_ = State::Done;
  return {};
}

std::vector<Message> ParamManager::on_set_value(const ParamValue& value, std::uint64_t /*now_us*/) {
  if (value.param_id != pending_name_) return {};
  Param decoded;
  if (!decode_value(value, decoded)) return {};
  remember(decoded);
  result_ = decoded;
  if (decoded.type != pending_type_ || decoded.value != pending_value_) {
    // This may be a late reply to an earlier read, so keep retrying before reporting it.
    mismatch_ = pending_name_ + ": vehicle echoed " + format_param_value(decoded);
    return {};
  }
  state_ = State::Done;
  return {};
}

std::vector<Message> ParamManager::on_message(const Message& message, std::uint64_t now_us) {
  if (!active()) return {};
  const auto* value = std::get_if<ParamValue>(&message);
  if (value == nullptr) return {};
  if (state_ == State::Listing || state_ == State::Fetching) return on_listed_value(*value, now_us);
  if (state_ == State::Reading) return on_read_value(*value, now_us);
  if (state_ == State::Setting) return on_set_value(*value, now_us);
  return {};
}

std::vector<Message> ParamManager::poll(std::uint64_t now_us) {
  if (!active() || now_us - last_tx_us_ < kRetryUs) return {};
  if (retries_ >= kMaxRetries) {
    fail(mismatch_.empty() ? "parameter transfer timed out" : mismatch_);
    return {};
  }
  ++retries_;
  last_tx_us_ = now_us;
  if (state_ == State::Listing || state_ == State::Fetching) {
    if (const auto missing = first_missing()) {
      state_ = State::Fetching;
      last_tx_ = request_read_index(*missing);
      return {last_tx_};
    }
    if (total_ == 0) {
      last_tx_ = request_list();
      return {last_tx_};
    }
  }
  return {last_tx_};
}

}  // namespace mavgs
