using System;
using System.IO;
using System.Linq;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.UI;

public class CompetitionUiGlyphTests
{
    [Serializable]
    class IconRecord { public string symbol; }
    [Serializable]
    class IconManifest { public int cell, columns, rows; public IconRecord[] icons; }

    [Test]
    public void EverySymbolMatchesTheBundledLucideAtlas()
    {
        var atlas = Resources.Load<Texture2D>("OperatorUi/LucideAtlas");
        Assert.IsNotNull(atlas, "The standalone Player must not need a network request for icons.");
        string path = Path.Combine(Application.dataPath, "../Tools/Presentation/Lucide/manifest.json");
        var manifest = JsonUtility.FromJson<IconManifest>(File.ReadAllText(path));
        Type symbols = Type.GetType(
            "NavigationSimulation.CompetitionUiGlyph+Symbol, Assembly-CSharp", true);
        Assert.That(Enum.GetNames(symbols), Is.EqualTo(manifest.icons.Select(icon => icon.symbol)));
        Assert.That(atlas.width, Is.EqualTo(manifest.cell * manifest.columns));
        Assert.That(atlas.height, Is.EqualTo(manifest.cell * manifest.rows));
    }

    [TestCase(true)]
    [TestCase(false)]
    public void CreatingGlyphProvidesRendererForRectClipping(bool useConstructor)
    {
        Type glyphType = Type.GetType(
            "NavigationSimulation.CompetitionUiGlyph, Assembly-CSharp", true);
        GameObject icon = useConstructor
            ? new GameObject("ObjectIcon", typeof(RectTransform), glyphType)
            : new GameObject("ObjectIcon", typeof(RectTransform));
        try
        {
            if (!useConstructor)
                icon.AddComponent(glyphType);

            CanvasRenderer renderer = icon.GetComponent<CanvasRenderer>();
            Assert.IsNotNull(renderer, "Glyphs must provide their own CanvasRenderer.");
            MaskableGraphic glyph = icon.GetComponent<MaskableGraphic>();
            Rect clipRect = new Rect(0, 0, 36, 36);

            Assert.DoesNotThrow(() => glyph.SetClipRect(clipRect, true));
            Assert.IsTrue(renderer.hasRectClipping);
            Assert.DoesNotThrow(() => glyph.SetClipRect(clipRect, false));
            Assert.IsFalse(renderer.hasRectClipping);
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(icon);
        }
    }
}
