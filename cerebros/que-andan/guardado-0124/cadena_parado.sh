cd /d/isaaclab/pato
# (08-11, Fabri: un cerebro que se quede PARADO arriba de la tabla quieta, arrancando en la pose en que termina la subida) base andar + agregado; premio: derecho, pies quietos, tabla quieta, 10 s
for i in 1 2 3 4 5 6 7 8; do
  OMNI_KIT_ACCEPT_EULA=yes VIVO_VISOR=1 PESOS_VIVO=pesos_parado.json VIVO=5 IMITA=2 TRANS=1 LIBRE=1 ANDAR_YA=1 AGR_ANDAR=1 T_TR=1 T_ANDAR=250 DUR_CRECE=1 EP_SEG=600 MANO_ANDA=alfa TABLA_SIEMPRE=1 TABLA_QUIETA=2 EQUILIBRIO=4 CAIDA=60 APOYO_V=1 PIVOTE=5.0 PIES_Z=4 BASE=andar ORI_MANO=1 INICIO=D:/isaaclab/pato/inicio_B.npz REF=ref_AB.npz CURRICULO=curriculo_parado.json CORRIDA=parado SUAVE=0.3 CABEZA=0 CAB_PITCH=0.5 python E:/_ent/placa/turno.py isaaclab-parado /d/isaaclab/env/Scripts/python.exe entrenar.py 500 2048 > parado.log 2>&1
  echo "$(date +%H:%M) vuelta $i" >> cadena_parado.log
done
