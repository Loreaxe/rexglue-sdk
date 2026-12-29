/**
 * @file        excrypt-overlay/excrypt_aes.c
 * @brief       The AES functions of ExCrypt on the portable Rijndael code alone
 *
 * This is excrypt_aes.c of ExCrypt (https://github.com/emoose/ExCrypt, commit 0880945) without its
 * AES-NI path, which followed a public gist that states no license. Every platform now takes the
 * path that ARM64 always took.
 *
 * Copyright (c) 2020, emoose
 * BSD 3-Clause License, see the LICENSE file of ExCrypt.
 */

#include <string.h>

#include "excrypt.h"

// reference rijndael implementation, from http://www.efgh.com/software/rijndael.htm
#include "rijndael.h"

void ExCryptAesKey(EXCRYPT_AES_STATE* state, const uint8_t* key)
{
  rijndaelSetupEncrypt((uint32_t*)state->keytabenc, key, 128);
  memcpy(state->keytabdec, state->keytabenc, sizeof(state->keytabdec));
  rijndaelSetupDecrypt((uint32_t*)state->keytabdec, key, 128);
}

void ExCryptAesEcb(const EXCRYPT_AES_STATE* state, const uint8_t* input, uint8_t* output, uint8_t encrypt)
{
  if (encrypt)
  {
    rijndaelEncrypt((uint32_t*)state->keytabenc, 10, input, output);
  }
  else
  {
    rijndaelDecrypt((uint32_t*)state->keytabdec, 10, input, output);
  }
}

void xorWithIv(const uint8_t* input, uint8_t* output, const uint8_t* iv)
{
  for (uint32_t i = 0; i < AES_BLOCKLEN; i++)
  {
    output[i] = input[i] ^ iv[i];
  }
}

void rijndaelCbcEncrypt(const uint32_t* rk, const uint8_t* input, uint32_t input_size, uint8_t* output, uint8_t* feed)
{
  uint8_t* iv = feed;
  for (uint32_t i = 0; i < input_size; i += AES_BLOCKLEN)
  {
    xorWithIv(input, output, iv);
    rijndaelEncrypt(rk, 10, output, output);
    iv = output;
    output += AES_BLOCKLEN;
    input += AES_BLOCKLEN;
  }
  // store IV in feed param for next call
  memcpy(feed, iv, AES_BLOCKLEN);
}

void rijndaelCbcDecrypt(const uint32_t* rk, const uint8_t* input, uint32_t input_size, uint8_t* output, uint8_t* feed)
{
  uint8_t current_input[AES_BLOCKLEN];
  uint8_t iv[AES_BLOCKLEN];
  memcpy(iv, feed, AES_BLOCKLEN);

  for (uint32_t i = 0; i < input_size; i += AES_BLOCKLEN)
  {
    memcpy(current_input, input, AES_BLOCKLEN);
    rijndaelDecrypt(rk, 10, input, output);
    xorWithIv(output, output, iv);
    memcpy(iv, current_input, AES_BLOCKLEN);

    output += AES_BLOCKLEN;
    input += AES_BLOCKLEN;
  }

  // Store the last ciphertext block in feed for the next call
  memcpy(feed, iv, AES_BLOCKLEN);
}

void ExCryptAesCbc(const EXCRYPT_AES_STATE* state, const uint8_t* input, uint32_t input_size, uint8_t* output, uint8_t* feed, uint8_t encrypt)
{
  if (encrypt)
  {
    rijndaelCbcEncrypt((uint32_t*)state->keytabenc, input, input_size, output, feed);
  }
  else
  {
    rijndaelCbcDecrypt((uint32_t*)state->keytabdec, input, input_size, output, feed);
  }
}

uint32_t* aesschedule_dectable(EXCRYPT_AES_SCHEDULE* state)
{
  return (uint32_t*)&state->keytab[state->num_rounds + 1]; // dec table starts at last entry of enc table
}

void ExCryptAesCreateKeySchedule(const uint8_t* key, uint32_t key_size, EXCRYPT_AES_SCHEDULE* state)
{
  if (key_size != 0x10 && key_size != 0x18 && key_size != 0x20)
  {
    return; // invalid key size, must be 128/192/256 bits
  }

  state->num_rounds = (key_size >> 2) + 5; // seems to be nr - 1 ?

  rijndaelSetupEncrypt((uint32_t*)state->keytab, key, key_size * 8);
  memcpy(aesschedule_dectable(state), state->keytab, (state->num_rounds + 2) * 0x10);
  rijndaelSetupDecrypt(aesschedule_dectable(state), key, key_size * 8);
}

void ExCryptAesCbcEncrypt(EXCRYPT_AES_SCHEDULE* state, const uint8_t* input, uint32_t input_size, uint8_t* output, uint8_t* feed)
{
  uint8_t* iv = feed;
  for (uint32_t i = 0; i < input_size; i += AES_BLOCKLEN)
  {
    xorWithIv(input, output, iv);
    rijndaelEncrypt((uint32_t*)state->keytab, state->num_rounds + 1, output, output);
    iv = output;
    output += AES_BLOCKLEN;
    input += AES_BLOCKLEN;
  }
  // store IV in feed param for next call
  memcpy(feed, iv, AES_BLOCKLEN);
}

void ExCryptAesCbcDecrypt(EXCRYPT_AES_SCHEDULE* state, const uint8_t* input, uint32_t input_size, uint8_t* output, uint8_t* feed)
{
  uint8_t current_input[AES_BLOCKLEN];
  uint8_t iv[AES_BLOCKLEN];
  memcpy(iv, feed, AES_BLOCKLEN);

  for (uint32_t i = 0; i < input_size; i += AES_BLOCKLEN)
  {
    memcpy(current_input, input, AES_BLOCKLEN);
    rijndaelDecrypt(aesschedule_dectable(state), state->num_rounds + 1, input, output);
    xorWithIv(output, output, iv);
    memcpy(iv, current_input, AES_BLOCKLEN);

    output += AES_BLOCKLEN;
    input += AES_BLOCKLEN;
  }

  // Store the last ciphertext block in feed for the next call
  memcpy(feed, iv, AES_BLOCKLEN);
}

void ExCryptAesEncryptOne(EXCRYPT_AES_SCHEDULE* state, const uint8_t* input, uint8_t* output)
{
  uint8_t feed[0x10];
  memset(feed, 0, 0x10);

  ExCryptAesCbcEncrypt(state, input, 0x10, output, feed);
}

void ExCryptAesDecryptOne(EXCRYPT_AES_SCHEDULE* state, const uint8_t* input, uint8_t* output)
{
  uint8_t feed[0x10];
  memset(feed, 0, 0x10);

  ExCryptAesCbcDecrypt(state, input, 0x10, output, feed);
}
