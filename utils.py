from settings import * 

def get_image(path, scale):
    image = pg.image.load(path)
    image = pg.transform.scale(image, (scale[0], scale[1]))
    return image

def render_text(surf, text: str, pos, offset, size: int, italic: bool, rgb: tuple, font='arial', bold=True):
    font = pg.font.SysFont(font, size, bold, italic)
    text_surface = font.render(text, False, rgb)
    surf.blit(text_surface, (pos[0] + offset[0], pos[1] + offset[1]))
    return text_surface   

def text_surface(text: str, size: int, italic: bool, rgb: tuple, font='arial', bold=True):
    font = pg.font.SysFont(font, size, bold, italic)
    text_surface = font.render(text, False, rgb)    
    return text_surface