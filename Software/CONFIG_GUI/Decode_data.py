#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Created on Thu Jun 15 13:25:13 2023

@author: ubuntu
"""
# from IPython import get_ipython
# if get_ipython() is not None:
#     get_ipython().magic('reset -sf')

import struct
import datetime
import numpy as np
from bitstring import BitArray
import psycopg2
import psycopg2.extras
import pandas as pd

TOB_F = [25, 31.5, 40, 50, 63, 80, 100, 125, 160, 200, 250, 315, 400, 500, 630, 
         800, 1000, 1250, 1600, 2000, 2500, 3150, 4000, 5000, 6300, 8000, 10000]

pl_base_bit = 64
pl_n_bits = 384

n_bytes_header = 15
n_bytes_payload	= 33
block_payloads	= 7

NFilters = 23
pl_base_bit_new = n_bytes_header*8
pl_delta_tob_int = NFilters*4
pl_n_bits_new = n_bytes_payload*8

def encode_delta_data(data_dict):
    # --- 1. CABECERA (IDÉNTICA) ---
    time_dt = data_dict['time'].to_pydatetime()
    time_int = int(time_dt.replace(tzinfo=datetime.timezone.utc).timestamp())
    header_bin = BitArray(bytes=struct.pack('I', time_int))
    header_bin.append(BitArray(bytes=struct.pack('<f', data_dict['lon'])))
    header_bin.append(BitArray(uint=int(data_dict['IMEI']), length=20))
    header_bin.append(BitArray(uint=data_dict['sat_n'], length=4))
    lat_int = int(data_dict['lat'])
    lat_dec = int(round((data_dict['lat'] - lat_int) * 1000000))
    header_bin.append(BitArray(uint=lat_int, length=8))
    header_bin.append(BitArray(uint=lat_dec, length=20))
    header_bin.append(BitArray(uint=data_dict['q'], length=3))
    header_bin.append(BitArray(uint=data_dict['timebase'], length=1))

    payload_bin = BitArray()
    
    # --- 2. PAYLOAD CON COMPRESIÓN ---
    prev_tob_ints = []
    prev_leq_int = 0

    for i, sample in enumerate(data_dict['samples']):
        if i == 0:
            # MUESTRA 0: Referencia completa (Fija, sin comprimir)
            for freq in sample['TOB']:
                payload_bin.append(BitArray(uint=int(round((freq - int(freq)) * 10)), length=4))
            for freq in sample['TOB']:
                int_val = int(freq)
                payload_bin.append(BitArray(uint=int_val, length=7))
                prev_tob_ints.append(int_val) # Guardar enteros de referencia
            
            prev_leq_int = int(sample['Leq'])
            payload_bin.append(BitArray(uint=prev_leq_int, length=7))
            payload_bin.append(BitArray(uint=int(round((sample['Leq'] - prev_leq_int) * 10)), length=4))
        else:
            # MUESTRAS 1 A 7: Compresión Delta
            # 2.1 Fracciones TOB (4 bits c/u, sin cambios)
            for freq in sample['TOB']:
                payload_bin.append(BitArray(uint=int(round((freq - int(freq)) * 10)), length=4))
            
            # 2.2 Deltas TOB enteros (5 bits c/u, complemento a 2)
            for j, freq in enumerate(sample['TOB']):
                curr_int = int(freq)
                delta = curr_int - prev_tob_ints[j]
                delta = max(-16, min(15, delta)) # Clipping para no desbordar
                payload_bin.append(BitArray(int=delta, length=5)) # int= asume signo
                prev_tob_ints[j] += delta # Actualizar referencia sincronizada con el servidor

            # 2.3 Delta Leq entero (5 bits) y fracción (4 bits)
            curr_leq_int = int(sample['Leq'])
            delta_leq = curr_leq_int - prev_leq_int
            delta_leq = max(-16, min(15, delta_leq)) # Clipping
            payload_bin.append(BitArray(int=delta_leq, length=5))
            prev_leq_int += delta_leq
            
            payload_bin.append(BitArray(uint=int(round((sample['Leq'] - int(sample['Leq'])) * 10)), length=4))

    return (header_bin + payload_bin).bytes

def decode_delta_data(raw_data, offline_leq_time=None):
    data_bin = BitArray(hex=raw_data)
    
    if len(data_bin) < 1896:
        raise ValueError(f"Trama truncada por la red: Se esperaban 1896 bits, llegaron {len(data_bin)}")
        
    decoded_data = {}
    time = struct.unpack('I', data_bin[:32].bytes)[0]
    decoded_data['time'] = datetime.datetime.utcfromtimestamp(time)
    lon = np.round(struct.unpack('<f', data_bin[32:64].bytes)[0], 6)    
    decoded_data['IMEI'] = '%06d' % int(data_bin[64:84].bin, 2)
    sat_n = int(data_bin[84:88].bin, 2)
    lat = int(data_bin[88:96].bin, 2) + int(data_bin[96:116].bin, 2)/1000000
    q = int(data_bin[116:119].bin, 2)
    decoded_data['timebase'] = int(data_bin[119:120].bin, 2)

    decoded_data['samples'] = {}
    cursor = 120 # Puntero arranca después de los 120 bits de la cabecera
    
    prev_tob_ints = []
    prev_leq_int = 0

    for jj in range(8): 
        
        if offline_leq_time is not None:
            # Modo Offline: Prevalece el valor de la GUI
            if offline_leq_time == 0:
                time_step = datetime.timedelta(milliseconds=125 * jj)
            else:
                time_step = datetime.timedelta(seconds=offline_leq_time * jj)
        else:
            # Modo Inalámbrico: Prevalece el bit de la cabecera
            if decoded_data['timebase'] == 1:
                time_step = datetime.timedelta(seconds=jj)
            else:
                time_step = datetime.timedelta(milliseconds=125 * jj)
            
        key = str(decoded_data['time'] + time_step)

        decoded_data['samples'][key] = {'TOB':{}}
        decoded_data['samples'][key]['q'] = q
        decoded_data['samples'][key]['sat_n'] = sat_n
        decoded_data['samples'][key]['lon'] = lon
        decoded_data['samples'][key]['lat'] = lat

        if jj == 0:
            # MUESTRA 0: Lectura base (264 bits)
            tob_fracs = []
            for _ in range(23):
                tob_fracs.append(int(data_bin[cursor:cursor+4].bin, 2) / 10)
                cursor += 4
            for ii, freq in enumerate(TOB_F[4:]):
                int_val = int(data_bin[cursor:cursor+7].bin, 2)
                prev_tob_ints.append(int_val)
                decoded_data['samples'][key]['TOB'][freq] = int_val + tob_fracs[ii]
                cursor += 7
                
            prev_leq_int = int(data_bin[cursor:cursor+7].bin, 2)
            cursor += 7
            leq_frac = int(data_bin[cursor:cursor+4].bin, 2) / 10
            cursor += 4
            decoded_data['samples'][key]['Leq'] = prev_leq_int + leq_frac
        else:
            # MUESTRAS 1 A 7: Lectura Delta (216 bits)
            tob_fracs = []
            for _ in range(23):
                tob_fracs.append(int(data_bin[cursor:cursor+4].bin, 2) / 10)
                cursor += 4
                
            for ii, freq in enumerate(TOB_F[4:]):
                delta = data_bin[cursor:cursor+5].int # .int lo jala como complemento a 2
                prev_tob_ints[ii] += delta
                decoded_data['samples'][key]['TOB'][freq] = prev_tob_ints[ii] + tob_fracs[ii]
                cursor += 5
                
            delta_leq = data_bin[cursor:cursor+5].int
            prev_leq_int += delta_leq
            cursor += 5
            leq_frac = int(data_bin[cursor:cursor+4].bin, 2) / 10
            cursor += 4
            decoded_data['samples'][key]['Leq'] = prev_leq_int + leq_frac

    return decoded_data

def encode_data(data_dict):
    """Genera la trama binaria de 48 bytes siguiendo el esquema establecido."""
    # Cabecera
    time_dt = data_dict['time'].to_pydatetime()
    time_int = int(time_dt.replace(tzinfo=datetime.timezone.utc).timestamp())
    
    header_bin = BitArray(bytes=struct.pack('I', time_int))
    header_bin.append(BitArray(bytes=struct.pack('<f', data_dict['lon'])))
    header_bin.append(BitArray(uint=int(data_dict['IMEI']), length=20))
    header_bin.append(BitArray(uint=data_dict['sat_n'], length=4))
    
    lat_int = int(data_dict['lat'])
    lat_dec = int(round((data_dict['lat'] - lat_int) * 1000000))
    header_bin.append(BitArray(uint=lat_int, length=8))
    header_bin.append(BitArray(uint=lat_dec, length=20))
    header_bin.append(BitArray(uint=data_dict['q'], length=3))
    header_bin.append(BitArray(uint=data_dict['timebase'], length=1))

    # Bloques de payload
    payload_bin = BitArray()
    for sample in data_dict['samples']:
        # Fracciones decimales TOB
        for freq in sample['TOB']:
            dec_val = int(round((freq - int(freq)) * 10))
            payload_bin.append(BitArray(uint=dec_val, length=4))
            
        # Enteros TOB
        for freq in sample['TOB']:
            int_val = int(freq)
            payload_bin.append(BitArray(uint=int_val, length=7))
            
        # Leq global
        leq_int = int(sample['Leq'])
        leq_dec = int(round((sample['Leq'] - leq_int) * 10))
        payload_bin.append(BitArray(uint=leq_int, length=7))
        payload_bin.append(BitArray(uint=leq_dec, length=4))

    return (header_bin + payload_bin).bytes

def decode_data(raw_data):
    data_bin = BitArray(hex=raw_data)
    
    decoded_data = {}
    
    #IMEI
    decoded_data['IMEI'] = '%06d' % int(data_bin[:20].bin, 2)
    
    #Leq timebase
    decoded_data['timebase'] = int(data_bin[20:32].bin, 2)
    
    #TIME
    time = struct.unpack('I', data_bin[32:64].bytes)[0]
    
    decoded_data['time'] = datetime.datetime.utcfromtimestamp(time)
    
    decoded_data['samples'] = {}
    
    for ii in range(5):
        base_bit = pl_base_bit + pl_n_bits*ii
        
        key = str(decoded_data['time'] + datetime.timedelta(seconds=(ii*decoded_data['timebase'])))
        
        #LAT
        decoded_data['samples'][key] = {'lat' : np.round(struct.unpack('<f', data_bin[base_bit: (base_bit + 32)].bytes)[0],6)}
    
        #LON
        decoded_data['samples'][key]['lon'] = np.round(struct.unpack('<f', data_bin[(base_bit + 32):(base_bit + 64)].bytes)[0],6)
        
        #TOB
        decoded_data['samples'][key]['TOB'] = {}
            
        for ii, freq in enumerate(TOB_F):
            decoded_data['samples'][key]['TOB'][freq] = int(data_bin[((base_bit + 172)+ii*7):((base_bit + 172)+(ii+1)*7)].bin, 2) + int(data_bin[((base_bit + 64)+ii*4):((base_bit + 64)+(ii+1)*4)].bin, 2)/10
                
        # SAT N
        decoded_data['samples'][key]['sat_n'] = int(data_bin[(base_bit + 361):((base_bit + 361)+4)].bin, 2)
        
        # Q
        decoded_data['samples'][key]['q'] = int(data_bin[(base_bit + 365):((base_bit + 365)+3)].bin, 2)
        
        # Leq
        decoded_data['samples'][key]['Leq'] = int(data_bin[(base_bit + 368):((base_bit + 368)+7)].bin, 2) + int(data_bin[(base_bit + 375):((base_bit + 375)+4)].bin, 2)/10
    
    
    return decoded_data

def decode_data_new(raw_data):
    data_bin = BitArray(hex=raw_data)
    
    decoded_data = {}

    #TIME
    time = struct.unpack('I', data_bin[:32].bytes)[0]
    decoded_data['time'] = datetime.datetime.utcfromtimestamp(time)
    
    #LON
    lon = np.round(struct.unpack('<f', data_bin[32:64].bytes)[0], 6)    
                            #TODO: Validate accuracy (seems last bit is not ok)
    
    #IMEI
    decoded_data['IMEI'] = '%06d' % int(data_bin[64:84].bin, 2)
        
    # SAT N
    sat_n = int(data_bin[84:88].bin, 2)
    
    #LAT
    lat = int(data_bin[88:96].bin, 2) + int(data_bin[96:116].bin, 2)/1000000
                            #TODO: Validate accuracy (seems last bit is not ok)
    
    # Q
    q = int(data_bin[116:119].bin, 2)
    
    #Leq timebase
    decoded_data['timebase'] = int(data_bin[119:120].bin, 2)

    decoded_data['samples'] = {}
    
    for jj in range(block_payloads):
        base_bit = pl_base_bit_new + pl_n_bits_new*jj
        
        if decoded_data['timebase'] == 1:
            time_step = datetime.timedelta(seconds=jj)
        else:
            time_step = datetime.timedelta(milliseconds=125 * jj)
            
        key = str(decoded_data['time'] + time_step)

        #TOB
        decoded_data['samples'][key] = {'TOB':{}}  
        for ii, freq in enumerate(TOB_F[4:]):
            decoded_data['samples'][key]['TOB'][freq] = (
                int(data_bin[(base_bit + pl_delta_tob_int + ii*7):(base_bit + pl_delta_tob_int + (ii+1)*7)].bin, 2) +
             int(data_bin[(base_bit+ii*4):(base_bit+(ii+1)*4)].bin, 2)/10 )

        # Leq
        decoded_data['samples'][key]['Leq'] = (int(data_bin[(base_bit + 253):((base_bit + 253)+7)].bin, 2) + 
                                               int(data_bin[(base_bit + 260):((base_bit + 260)+4)].bin, 2)/10 )
        
        decoded_data['samples'][key]['q'] = q
        decoded_data['samples'][key]['sat_n'] = sat_n
        decoded_data['samples'][key]['lon'] = lon
        decoded_data['samples'][key]['lat'] = lat
        
    return decoded_data

class postgresql ():
    def __init__(self, host="localhost", db="LPWGNS",
            user="postgres", passw="chiquito", port = 5435):
          super().__init__()
          self.host = host
          self.db = db
          self.user = user
          self.passw = passw
          self.port = port
          self.conn = None
          self.cur = None
          self.connect()
          
    def connect(self):
        try:
            self.conn = psycopg2.connect(host=self.host, database=self.db,
                    user=self.user, password=self.passw, port=self.port)
            self.cur = self.conn.cursor()
            self.cur.execute('SELECT version()')
            db_version = self.cur.fetchone()

            print(db_version)
            
        except (Exception, psycopg2.DatabaseError) as error:
            print(error)
    
    def insert_data(self, data_dict):
        try:
            keys = list(data_dict['samples'].keys())
            total_samples = len(keys)
            
            # Loop through all samples
            for i, key in enumerate(keys):
                sample = data_dict['samples'][key]
                
                # Asignar coordenadas solo a la última muestra del bloque
                if i == total_samples - 1:
                    pos_val = "'SRID=4326;POINT(%f %f)'" % (sample['lon'], sample['lat'])
                else:
                    pos_val = "NULL"
                    
                # Inyección de parámetros segura para evitar errores de comillas
                sql_base = """INSERT INTO public.noise( sensor_id, datetime, pos, sat_n, q, "Leq", 
                    tob_18, tob_19, tob_20, tob_21, tob_22, 
                    tob_23, tob_24, tob_25, tob_26, tob_27, tob_28, tob_29, tob_30, tob_31, 
                    tob_32, tob_33, tob_34, tob_35, tob_36, tob_37, tob_38, tob_39, tob_40)
                    VALUES ( (SELECT id_sensor FROM public.sensors WHERE position('%s' in imei)=9), '%s', %s, %%d, %%d, %%f, 
                          %%f, %%f, %%f, %%f, %%f, %%f, %%f, %%f, %%f, %%f, 
                          %%f, %%f, %%f, %%f, %%f, %%f, %%f, %%f, %%f, %%f, %%f, %%f, %%f);""" % (data_dict['IMEI'], key, pos_val)
                          
                sql = sql_base % (
                     tuple([sample['sat_n'], sample['q'], sample['Leq']]) + 
                     tuple([sample['TOB'][TOB] for TOB in TOB_F[4:]])
                )
                         
                self.cur.execute(sql)
                print(key, " inserted")
                
            # Commit only after all items in the dictionary are processed successfully
            self.conn.commit()
            return 0
            
        except psycopg2.errors.UniqueViolation as error:
            print("Duplicated key! - ", error) 
            self.conn.rollback()
            return 0
            
        except (Exception, psycopg2.DatabaseError) as error:
            # Rollback any failed transaction to prevent deadlocks
            self.conn.rollback()
            print("Insert error:", error)   
            return -1
        
    def get_recent_data_for_interpolation(self, imei, minutes_back=5):
        """
        Retrieves recent data for a specific IMEI to perform spatial interpolation.
        Uses the maximum recorded datetime as the anchor to avoid timezone offsets.
        Returns a list of tuples: (id_meas, datetime, lat, lon).
        """
        query = """
            SELECT n.id_meas, n.datetime, ST_Y(n.pos::geometry) as lat, ST_X(n.pos::geometry) as lon
            FROM public.noise n
            JOIN public.sensors s ON n.sensor_id = s.id_sensor
            WHERE POSITION(%s IN s.imei) = 9 
              AND n.datetime >= (
                  SELECT MAX(n2.datetime) 
                  FROM public.noise n2 
                  JOIN public.sensors s2 ON n2.sensor_id = s2.id_sensor 
                  WHERE POSITION(%s IN s2.imei) = 9
              ) - (%s * INTERVAL '1 MINUTE')
            ORDER BY n.datetime ASC;
        """
        try:
            imei_str = str(imei).strip()
            # Se pasa el imei dos veces (una para la consulta principal y otra para la subconsulta)
            self.cur.execute(query, (imei_str, imei_str, minutes_back))
            return self.cur.fetchall()
        except Exception as e:
            print(f"[DB Error] Fetching data for interpolation failed: {e}")
            self.conn.rollback()
            return []

    def update_interpolated_coordinates(self, update_list):
        """
        Updates the database with the newly interpolated coordinates.
        Uses execute_values for efficient batch updating.
        update_list format: [[id_meas1, lat1, lon1], [id_meas2, lat2, lon2], ...]
        """
        query = """
            UPDATE public.noise AS n
            SET pos = ST_SetSRID(ST_MakePoint(v.lon, v.lat), 4326)::geography
            FROM (VALUES %s) AS v(id_meas, lat, lon)
            WHERE n.id_meas = v.id_meas;
        """
        try:
            # Changed self.cursor to self.cur
            psycopg2.extras.execute_values(self.cur, query, update_list)
            self.conn.commit()
        except Exception as e:
            print(f"[DB Error] Updating interpolated coordinates failed: {e}")
            self.conn.rollback()
            
    def disconnect(self):
        if self.conn is not None:
            self.conn.close()
            print('Database connection closed.')
    

if __name__ == "__main__":
    
    raw = "24826d38034faf4210cc990c54640194885011673885144539438609522046ad6ab5ec56ae56b162b509d2a34074dba0799155082310666054250815ca93a34cb16ab60c972f58b56ac52a13244274e3a5515422998387368394282095ab952248ad62a60c972f58b562c52a13244278dba6720978808953924832048695ab562450b162b60c56af58b56ab52a13244074dba4299199143466429335272245aa54264ab162b5cc562e58b15ab509d2a34074db991610934212476751785844962a532b48b54ac5ec56ae56b15ab509d2a34074dba02498042353659589111497264991a84cad52b5ec562e54b15aa52a13244074e3a0"
    decoded = decode_data_new(raw)


    # raw = "a7436d38034faf4210cc990c546401090977279092251832597165ac8fa44a8d3ad58b96274c994294ea13a750a543402435083903295901096812658b90a4568d32f58bd6254c954294e9d3a750a13b320980627585720277465226752cd0a3529532f54b95a64c993a94e9d32750a13b310217531033168227352028052d0fa54c913af58b96a64e9d4294e9d32750a143372941165122658279897572062bcfa4489143056b95a54c993a84c9932750a54330147966451105463005308125cd102340913ae58b15a44c993284c993274ea13b244444814386947891104139050cd2243e953b256a95a54a953284c9d32750a14329"
    # decoded2 = decode_data_new(raw)
    
    #raw = "10ced001397c9464673e26423bab00402950048374451000083222905693c80fa448851a1449533762a15a746850213e6cb1528509ce6720673e26423bab0040837173379484669037675828736387cfa6487d0a044952b762a152746890203e6cc962e5cc4e6820673e26423bab0040571194889234280781412488761347502342851a04495337629d5a644890213e6cb142850a4e6720673e26423bab004062949731062545976234730924336810a44689223469933762a152644890213e70d163060d4e6820673e26423bab0040068152016677415580107366226346cfa24085222449533762a15a644890213e6cb1428509ce6840"
    # raw = "1e2400013bdc0e6600000000000000001186205950500000000000000002e5870820306911634800000000000000000000000000000060a00000000000000000309555014940000000000000000284c7141e0c50e122c88000000000000000000000000000006080000000000000000014887987820000000000000000028549962c20592122c900000000000000000000000000000060a000000000000000006117140557900000000000000002a483922a106931238880000000000000000000000000000062000000000000000000104035501770000000000000000222839010185171a3888000000000000000000000000000006100"
    # raw = "1e2400013cdc0e66000000000000000012608038799000000000000000030507111a24494123880000000000000000000000000000006100000000000000000056413047160000000000000000024446911e205110a209000000000000000000000000000000624000000000000000004509642818100000000000000002c4c7871a2c7151a388000000000000000000000000000000620000000000000000006078607872800000000000000002a5068f2644389123c880000000000000000000000000000061000000000000000000376595540310000000000000000204470e204048f1a30a0000000000000000000000000000006260" 
    # decoded = decode_data(raw)
    
    # for key in decoded['samples'].keys():
    #     print(key, decoded['samples'][key]['Leq'])
    
    # pgsql_handle = postgresql(host="localhost", db="LPWGNS",
    #                           user="postgres", passw="chiquito", port=5432)
    # pgsql_handle.insert_data(decoded)
    # pgsql_handle.disconnect()
