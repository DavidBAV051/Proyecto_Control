import cv2

aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_25h9)

tags = {
    1: "TRACK",
    2: "PAUSE",
    3: "STOP",
}

tamano_px = 600   # Resolución nítida del marcador
margen_px = 120   # Margen blanco obligatorio (quiet zone) para que OpenCV detecte el contorno

for tag_id, nombre in tags.items():
    img = cv2.aruco.generateImageMarker(aruco_dict, tag_id, tamano_px)
    img_con_borde = cv2.copyMakeBorder(
        img, margen_px, margen_px, margen_px, margen_px,
        cv2.BORDER_CONSTANT, value=255
    )
    archivo = f"apriltag_25h9_id{tag_id}_{nombre}.png"
    cv2.imwrite(archivo, img_con_borde)
    print(f"Generado: {archivo}")
