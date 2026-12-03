classdef SL_Vol3D < matlab.System
    % Vol 3D animé : la charge traverse la scène en ligne droite ; à chaque image, les cônes de
    % vue des capteurs suivent et les points vus s'affichent en temps réel (une trame par LiDAR,
    % détections au niveau objet pour le radar, les caméras et les télémètres, câbles en rouge),
    % avec la distance à laquelle chaque capteur voit les câbles pour la première fois. La vidéo
    % est enregistrée en MP4. Entrée 1 : bloc « Plateau capteurs » ; entrée 2 : bloc « Scène ».
    % Calcul : sl_vol_anime.

    properties (Nontunable)
        % Vitesse de vol (km/h)
        VitesseKmh = 50
        % Départ de la trajectoire : x (m)
        XDepart = -40
        % Arrivée de la trajectoire : x (m) (ligne électrique de la scène BTP vers x = 31 m)
        XArrivee = 25
        % Décalage latéral de la trajectoire : y (m)
        DecalageY = 0
        % Images par seconde
        Cadence = 10
        % Traînée : durée d'affichage des points déjà vus (s), 0 = image courante seulement
        Persistance = 1
        % Caméra
        Camera = 'Vue d''ensemble'
        % Jouer en temps réel (ralentit l'affichage si le calcul va plus vite)
        TempsReel (1,1) logical = true
        % Enregistrer la vidéo MP4 (dossier simulink\figures)
        EnregistrerVideo (1,1) logical = true
        % Nom du fichier vidéo (<nom>_vol.mp4)
        NomFichier = 'architecture'
    end

    properties (Constant, Hidden)
        CameraSet = matlab.system.StringSet({'Vue d''ensemble', 'Suit la charge'})
    end

    properties (Access = private)
        Fait = false
    end

    methods (Access = protected)
        function stepImpl(obj, D, S)
            if obj.Fait, return, end
            obj.Fait = true;
            if strcmp(obj.Camera, 'Suit la charge'), cam = 'suit'; else, cam = 'ensemble'; end
            sl_vol_anime(sl_architecture(D), S, struct('vitesse_kmh', obj.VitesseKmh, ...
                'x_depart', obj.XDepart, 'x_arrivee', obj.XArrivee, 'y', obj.DecalageY, ...
                'cadence', obj.Cadence, 'persistance', obj.Persistance, 'camera', cam, ...
                'temps_reel', obj.TempsReel, 'video', obj.EnregistrerVideo, ...
                'nom', strrep(char(obj.NomFichier), '''', '')));
        end

        function resetImpl(obj)
            obj.Fait = false;
        end

        function n = getNumInputsImpl(~)
            n = 2;
        end

        function n = getNumOutputsImpl(~)
            n = 0;
        end

        function [n1, n2] = getInputNamesImpl(~)
            n1 = 'plateau';
            n2 = 'scène';
        end

        function icone = getIconImpl(~)
            icone = {'Vol 3D animé', 'trajectoire + points vus', 'en temps réel (MP4)'};
        end
    end

    methods (Static, Access = protected)
        function header = getHeaderImpl
            header = matlab.system.display.Header('SL_Vol3D', 'Title', 'Vol 3D animé', ...
                'Text', ['La charge traverse la scène en ligne droite ; à chaque image, les cônes ' ...
                'des capteurs suivent et les points vus s''affichent (une trame par LiDAR). Vidéo ' ...
                'MP4 dans simulink\figures. Lancer le modèle (Run, temps final 0) : l''animation ' ...
                'se calcule et se joue dans une figure.']);
        end

        function groups = getPropertyGroupsImpl
            traj = matlab.system.display.Section('Title', 'Trajectoire', 'PropertyList', ...
                {'VitesseKmh', 'XDepart', 'XArrivee', 'DecalageY'});
            aff = matlab.system.display.Section('Title', 'Affichage et vidéo', 'PropertyList', ...
                {'Cadence', 'Persistance', 'Camera', 'TempsReel', 'EnregistrerVideo', 'NomFichier'});
            groups = [traj, aff];
        end

        function simMode = getSimulateUsingImpl
            simMode = 'Interpreted execution';
        end

        function flag = showSimulateUsingImpl
            flag = false;
        end
    end
end
