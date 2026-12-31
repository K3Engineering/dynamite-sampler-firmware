#include <esp_log.h>
#include <nvs.h>
#include <nvs_flash.h>

#include "dynamite_sampler_api.h"
#include "user_kvs.h"

#include <stdlib.h>
#include <string.h>

constexpr char TAG[] = "KVS";

constexpr char DYNA_PERSIST_PARTITION[] = "DynaPersistent";
static_assert(sizeof(DYNA_PERSIST_PARTITION) <= NVS_PART_NAME_MAX_SIZE);

constexpr char FACTORY_NSPACE[] = "Factory";
constexpr char USER_NSPACE[] = "User";
constexpr char SETTINGS_NSPACE[] = "Settings";
static_assert(sizeof(FACTORY_NSPACE) <= NVS_NS_NAME_MAX_SIZE);
static_assert(sizeof(USER_NSPACE) <= NVS_NS_NAME_MAX_SIZE);
static_assert(sizeof(SETTINGS_NSPACE) <= NVS_NS_NAME_MAX_SIZE);

constexpr size_t USER_KVS_MAX_KEY_LEN = 15; // does not incude terminating 0
static_assert(USER_KVS_MAX_KEY_LEN < NVS_KEY_NAME_MAX_SIZE);
constexpr size_t USER_KVS_MAX_VAL_LEN = 128; // does not incude terminating 0
static_assert(USER_KVS_MAX_KEY_LEN + 1 + USER_KVS_MAX_VAL_LEN + 1 <= USER_KVS_NETWORK_FRAME_LENGTH);

constexpr char BOARD_MODEL_KEY[] = "board_model";
constexpr char DEVICE_NAME_KEY[] = "device_name";

bool initUserKeyValStorage() { return ESP_OK == nvs_flash_init_partition(DYNA_PERSIST_PARTITION); }

static esp_err_t kvsReadString(const char *partition, const char *nsp, const char *key, char *out,
                               size_t outLen) {
	if (strlen(key) > USER_KVS_MAX_KEY_LEN) {
		return ESP_ERR_NVS_NOT_FOUND;
	}
	nvs_handle_t handle;
	esp_err_t err = nvs_open_from_partition(partition, nsp, NVS_READONLY, &handle);
	if (ESP_OK != err) {
		return err;
	}
	err = nvs_get_str(handle, key, out, &outLen);
	nvs_close(handle);
	return err;
}

esp_err_t kvsReadBoardModel(char *out, size_t outLen) {
	return kvsReadString(DYNA_PERSIST_PARTITION, FACTORY_NSPACE, BOARD_MODEL_KEY, out, outLen);
}

esp_err_t kvsReadDeviceName(char *out, size_t outLen) {
	return kvsReadString(NVS_DEFAULT_PART_NAME, SETTINGS_NSPACE, DEVICE_NAME_KEY, out, outLen);
}

constexpr size_t splitKeyVal(const char *cmd) {
	for (size_t idx = 0; (idx <= USER_KVS_MAX_KEY_LEN) && cmd[idx]; ++idx) {
		if (cmd[idx] == '=') {
			size_t valLen = strlen(cmd + idx + 1);
			if (valLen && (valLen <= USER_KVS_MAX_VAL_LEN)) {
				return idx;
			}
			return 0;
		}
	}
	return 0;
}

static KvsResult kvsResultFromEspErr(esp_err_t err) {
	if (ESP_OK == err) {
		return KvsResult::Ok;
	}
	if (ESP_ERR_NVS_NOT_FOUND == err) {
		return KvsResult::Rejected;
	}
	return KvsResult::Error;
}

static KvsResult writeKeyVal(const char *partition, const char *nsp, const char *cmd,
                             bool appendOnly) {
	// "k...=v..." key=value, null terminated
	size_t delimiterIdx = splitKeyVal(cmd);
	if (delimiterIdx == 0) {
		return KvsResult::Rejected;
	}
	char key[USER_KVS_MAX_KEY_LEN + 1]{0};
	memcpy(key, cmd, delimiterIdx);
	const char *val = cmd + (delimiterIdx + 1);
	nvs_handle_t handle;
	esp_err_t err = nvs_open_from_partition(partition, nsp, NVS_READWRITE, &handle);
	if (ESP_OK != err) {
		return kvsResultFromEspErr(err);
	}
	if (appendOnly && (ESP_OK == nvs_find_key(handle, key, nullptr))) {
		nvs_close(handle);
		return KvsResult::Rejected;
	}
	err = nvs_set_str(handle, key, val);
	if (ESP_OK == err) {
		err = nvs_commit(handle);
	}
	nvs_close(handle);
	return kvsResultFromEspErr(err);
}

static KvsResult readKey(const char *partition, const char *nsp, const char *key, char *reply,
                         size_t replySz) {
	return kvsResultFromEspErr(kvsReadString(partition, nsp, key, reply, replySz));
}

static KvsResult deleteKey(const char *partition, const char *nsp, const char *key) {
	if (strlen(key) > USER_KVS_MAX_KEY_LEN) {
		return KvsResult::Rejected;
	}
	nvs_handle_t handle;
	esp_err_t err = nvs_open_from_partition(partition, nsp, NVS_READWRITE, &handle);
	if (ESP_OK != err) {
		return kvsResultFromEspErr(err);
	}
	err = nvs_erase_key(handle, key);
	if (ESP_OK == err) {
		err = nvs_commit(handle);
	}
	nvs_close(handle);
	return kvsResultFromEspErr(err);
}

static KvsResult readByIdx(const char *partition, const char *nsp, const char *cmd, char *reply,
                           size_t replySz) {
	// "N..." number in hex, null terminated
	if (replySz <= USER_KVS_MAX_KEY_LEN + 10) {
		return KvsResult::Rejected;
	}
	const size_t startIdx = strtoul(cmd, nullptr, 16);
	nvs_handle_t handle = 0;
	esp_err_t err = nvs_open_from_partition(partition, nsp, NVS_READONLY, &handle);
	if (ESP_OK != err) {
		return kvsResultFromEspErr(err);
	}
	nvs_iterator_t it = 0;
	err = nvs_entry_find_in_handle(handle, NVS_TYPE_ANY, &it);
	for (size_t i = 0; (ESP_OK == err) && (i < startIdx); ++i) {
		err = nvs_entry_next(&it);
	}
	if (ESP_OK == err) {
		nvs_entry_info_t info;
		err = nvs_entry_info(it, &info);
		if (ESP_OK == err) {
			size_t keyLen = strlen(info.key);
			memcpy(reply, info.key, keyLen);
			reply[keyLen] = '=';
			utoa(info.type, reply + keyLen + 1, 16);
		}
	}
	nvs_release_iterator(it);
	nvs_close(handle);
	return kvsResultFromEspErr(err);
}

static KvsResult readRange(const char *partition, const char *nsp, const char *cmd, char *reply,
                           size_t replySz) {
	// "N..." number in hex, null terminated
	if (replySz <= USER_KVS_MAX_KEY_LEN + 10) {
		return KvsResult::Rejected;
	}
	nvs_handle_t handle = 0;
	esp_err_t err = nvs_open_from_partition(partition, nsp, NVS_READONLY, &handle);
	if (ESP_OK != err) {
		return kvsResultFromEspErr(err);
	}
	const size_t startIdx = strtoul(cmd, nullptr, 16);
	nvs_iterator_t it = nullptr;
	err = nvs_entry_find_in_handle(handle, NVS_TYPE_STR, &it);
	for (size_t i = 0; (ESP_OK == err) && (i < startIdx); ++i) {
		err = nvs_entry_next(&it);
	}
	size_t offset = 0;
	size_t composedPairCount = 0;
	reply[offset++] = '0';
	reply[offset++] = '0';
	while (ESP_OK == err) {
		nvs_entry_info_t info;
		err = nvs_entry_info(it, &info);
		if (ESP_OK != err) {
			break;
		}
		char val[USER_KVS_MAX_VAL_LEN + 1];
		size_t valSz = sizeof(val);
		esp_err_t strErr = nvs_get_str(handle, info.key, val, &valSz);
		if (ESP_OK != strErr) {
			err = strErr;
			break;
		}
		const size_t keyLen = strlen(info.key);
		const size_t valLen = valSz - 1; // valSz includes the null terminator
		const size_t needed = sizeof('\n') + keyLen + sizeof('=') + valLen;
		// Stop if this pair + final null terminator won't fit
		if (offset + needed > replySz) {
			break;
		}
		reply[offset++] = '\n';
		memcpy(reply + offset, info.key, keyLen);
		offset += keyLen;
		reply[offset++] = '=';
		memcpy(reply + offset, val, valLen);
		offset += valLen;

		if (++composedPairCount >= 255) {
			break;
		}
		err = nvs_entry_next(&it);
	}
	static constexpr char hexChr[] = "0123456789ABCDEF";
	reply[0] = hexChr[(composedPairCount + startIdx) >> 4];
	reply[1] = hexChr[(composedPairCount + startIdx) & 0x0F];
	nvs_release_iterator(it);
	nvs_close(handle);
	if (ESP_ERR_NVS_NOT_FOUND == err) {
		err = ESP_OK;
	}
	return kvsResultFromEspErr(err);
}
/*
static bool debugLog(const char *nameSpace) {
    nvs_handle_t handle = 0;
    if (ESP_OK !=
        nvs_open_from_partition(DYNA_PERSIST_PARTITION, nameSpace, NVS_READONLY, &handle)) {
        return false;
    }
    nvs_iterator_t it = 0;
    esp_err_t err = nvs_entry_find_in_handle(handle, NVS_TYPE_ANY, &it);
    while (ESP_OK == err) {
        nvs_entry_info_t info;
        err = nvs_entry_info(it, &info);
        if (ESP_OK == err) {
            ESP_LOGI(TAG, "'%s::%s' %x", info.namespace_name, info.key, info.type);
            if (info.type == NVS_TYPE_STR) {
                char val[USER_KVS_MAX_VAL_LEN + 1];
                size_t valSz = sizeof(val);
                if (ESP_OK == nvs_get_str(handle, info.key, val, &valSz)) {
                    ESP_LOGI(TAG, "   ='%s'", val);
                }
            }
        }
        err = nvs_entry_next(&it);
    }
    nvs_release_iterator(it);
    nvs_close(handle);
    return true;
}
*/

constexpr const char *nameSpace(char folderCode) {
	switch (folderCode) {
	case UserKvsFolderFactory:
		return FACTORY_NSPACE;
	case UserKvsFolderUser:
		return USER_NSPACE;
	case UserKvsFolderSettings:
		return SETTINGS_NSPACE;
	default:
		return nullptr;
	}
}

constexpr const char *partitionName(char folderCode) {
	switch (folderCode) {
	case UserKvsFolderFactory:
		[[fallthrough]];
	case UserKvsFolderUser:
		return DYNA_PERSIST_PARTITION;
	case UserKvsFolderSettings:
		return NVS_DEFAULT_PART_NAME;
	default:
		return nullptr;
	}
}

KvsResult processKvsCommand(const char *rq, size_t rqLen, char *reply, size_t replySz) {
	const size_t dataOffset = KVS_CMD_LEN + 1;
	if (rqLen < dataOffset) {
		return KvsResult::Rejected;
	}
	if (memchr(rq, 0, rqLen)) {
		return KvsResult::Rejected;
	}
	const char *part = partitionName(rq[KVS_CMD_LEN]);
	const char *nsp = nameSpace(rq[KVS_CMD_LEN]);
	if (!(part && nsp)) {
		return KvsResult::Rejected;
	}
	const bool isFactory = (rq[KVS_CMD_LEN] == UserKvsFolderFactory);
	if (0 == memcmp(rq, CmdKvsSet, KVS_CMD_LEN)) {
		return writeKeyVal(part, nsp, rq + dataOffset, isFactory);
	}
	if (0 == memcmp(rq, CmdKvsGet, KVS_CMD_LEN)) {
		return readKey(part, nsp, rq + dataOffset, reply, replySz);
	}
	if (0 == memcmp(rq, CmdKvsDelete, KVS_CMD_LEN)) {
		if (isFactory) {
			return KvsResult::Rejected;
		}
		return deleteKey(part, nsp, rq + dataOffset);
	}
	if (0 == memcmp(rq, CmdKvsGetByIdx, KVS_CMD_LEN)) {
		return readByIdx(part, nsp, rq + dataOffset, reply, replySz);
	}
	if (0 == memcmp(rq, CmdKvsGetRange, KVS_CMD_LEN)) {
		return readRange(part, nsp, rq + dataOffset, reply, replySz);
	}
	return KvsResult::Rejected;
}
